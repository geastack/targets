// BluetoothSpeaker: a Classic Bluetooth loudspeaker (A2DP sink) with the phone's
// track titles and transport keys (AVRCP controller) and a shared volume (AVRCP
// target). The bring-up order and profile set follow ESP-IDF's a2dp_sink_stream
// example, which supports the ESP32-S31.
#include "platform/bluetooth_speaker.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <functional>
#include <mutex>
#include <utility>

#include "audio.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "platform/internal_stack.h"

namespace {
using namespace gea::platform::bluetooth_speaker;
using gea::platform::audio::AudioSystem;
constexpr char kTag[] = "bt_speaker";
constexpr int kDeviceRate = gea::platform::audio::deviceSampleRate;

// ---- The music between the phone and the mixer ----

// Decoded stereo frames, written by the Bluetooth task and read by the audio
// task. A phone sends in bursts and by its own clock, so playback starts with
// kCushion waiting and then steers toward it by playing up to 0.4% faster or
// slower, which no one hears; without that the buffer slowly runs dry or over.
class MusicBuffer {
public:
	bool allocate()
	{
		if (!frames_) {
			frames_ = static_cast<std::int16_t *>(heap_caps_malloc(kFrames * 2 * sizeof(std::int16_t), MALLOC_CAP_SPIRAM));
		}
		return frames_ != nullptr;
	}

	void release()
	{
		heap_caps_free(frames_);
		frames_ = nullptr;
	}

	void setFormat(int rate, int channels)
	{
		rate_.store(rate, std::memory_order_relaxed);
		channels_.store(channels, std::memory_order_relaxed);
	}

	int rate() const { return rate_.load(std::memory_order_relaxed); }

	// Only while nothing pulls.
	void restart()
	{
		read_.store(written_.load(std::memory_order_acquire), std::memory_order_release);
		phase_ = 0;
		priming_ = true;
		level_ = cushion();
	}

	void push(const std::int16_t *pcm, std::size_t samples)
	{
		const unsigned channels = channels_.load(std::memory_order_relaxed);
		const unsigned count = samples / channels;
		const unsigned w = written_.load(std::memory_order_relaxed);
		if (kFrames - (w - read_.load(std::memory_order_acquire)) < count) {
			++overruns;
			return;
		}
		for (unsigned i = 0; i < count; ++i) {
			std::int16_t *frame = frames_ + ((w + i) % kFrames) * 2;
			frame[0] = pcm[i * channels];
			frame[1] = pcm[i * channels + channels - 1];
		}
		written_.store(w + count, std::memory_order_release);
	}

	// Stereo frames at the device's rate, for the mixer.
	std::size_t pull(std::int16_t *out, std::size_t wanted)
	{
		unsigned r = read_.load(std::memory_order_relaxed);
		const unsigned available = written_.load(std::memory_order_acquire) - r;
		if (priming_) {
			if (available < static_cast<unsigned>(cushion())) return 0;
			priming_ = false;
		}
		level_ += (available - level_) * 0.02f;
		const float drift = std::clamp((level_ - cushion()) / cushion(), -1.0f, 1.0f) * 0.004f;
		const auto step = static_cast<std::uint32_t>(rate() / static_cast<float>(kDeviceRate) * (1.0f + drift) * kOne);

		std::size_t made = 0;
		unsigned used = 0;
		// Each output lies between the second and third of four frames.
		while (made < wanted && used + 4 <= available) {
			const float t = phase_ / static_cast<float>(kOne);
			for (int side = 0; side < 2; ++side) {
				const float a = at(r + used, side), b = at(r + used + 1, side);
				const float c = at(r + used + 2, side), d = at(r + used + 3, side);
				const float value = b + 0.5f * t * (c - a + t * (2 * a - 5 * b + 4 * c - d + t * (3 * (b - c) + d - a)));
				out[made * 2 + side] = static_cast<std::int16_t>(std::lround(std::clamp(value, -32768.0f, 32767.0f)));
			}
			++made;
			phase_ += step;
			used += phase_ / kOne;
			phase_ %= kOne;
		}
		used = std::min(used, available);
		read_.store(r + used, std::memory_order_release);
		if (made < wanted) {
			priming_ = true;
			++underruns;
		}
		return made;
	}

	std::atomic<unsigned> overruns{0}, underruns{0};

private:
	static constexpr unsigned kFrames = 16384;
	static constexpr std::uint32_t kOne = 1u << 16;
	static constexpr float kCushionSeconds = 0.15f;

	float cushion() const { return rate() * kCushionSeconds; }
	float at(unsigned index, int side) const { return frames_[(index % kFrames) * 2 + side]; }

	std::int16_t *frames_ = nullptr;
	std::atomic<unsigned> written_{0}, read_{0};
	std::atomic<int> rate_{44100}, channels_{2};
	std::uint32_t phase_ = 0;
	float level_ = 0;
	bool priming_ = true;
};

MusicBuffer music;
std::uint64_t stream = 0;

// ---- What the app sees ----

std::mutex lock;
Status status;
std::string texts[4];
esp_bd_addr_t phone = {};
esp_avrc_rn_evt_cap_mask_t phoneNotifies = {};
bool controllable = false;
// The phone's volume scale, 0..127, and whether it waits to hear of a change.
int absoluteVolume = 0;
bool phoneWantsVolume = false;
SemaphoreHandle_t profileEnded = nullptr;

template <class Change> void change(Change &&apply)
{
	std::lock_guard<std::mutex> guard(lock);
	apply();
	++status.sequence;
}

std::string &text(Text which) { return texts[static_cast<int>(which)]; }

int percentOf(int absolute) { return (absolute * 100 + 63) / 127; }

std::uint8_t nextLabel()
{
	static std::atomic<unsigned> label{0};
	return label.fetch_add(1) % 16;
}

// ---- Music (A2DP) ----

void stopStream()
{
	if (!stream) return;
	AudioSystem::stopPcmStream(stream);
	stream = 0;
	ESP_LOGI(kTag, "music stopped (%u underruns, %u overruns)", music.underruns.exchange(0), music.overruns.exchange(0));
}

void startStream()
{
	stopStream();
	music.restart();
	stream = AudioSystem::playPcmStream([](std::int16_t *out, std::size_t frames) { return music.pull(out, frames); }, 2);
	ESP_LOGI(kTag, "music at %d Hz, speaker at %d Hz", music.rate(), kDeviceRate);
}

void onMusic(const std::uint8_t *data, std::uint32_t length)
{
	music.push(reinterpret_cast<const std::int16_t *>(data), length / sizeof(std::int16_t));
}

void onMusicEvent(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
	switch (event) {
	case ESP_A2D_CONNECTION_STATE_EVT:
		if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
			change([&] {
				std::memcpy(phone, param->conn_stat.remote_bda, sizeof(phone));
				status.connected = true;
			});
			// One phone at a time.
			esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
			esp_bt_gap_read_remote_name(param->conn_stat.remote_bda);
		} else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
			stopStream();
			bool running = false;
			change([&] {
				status.connected = status.playing = false;
				for (auto &entry : texts) entry.clear();
				running = status.running;
			});
			if (running) esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
		}
		break;
	case ESP_A2D_AUDIO_STATE_EVT: {
		const bool playing = param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED;
		if (playing) startStream();
		else stopStream();
		change([&] { status.playing = playing; });
		break;
	}
	case ESP_A2D_AUDIO_CFG_EVT:
		if (param->audio_cfg.mcc.type == ESP_A2D_MCT_SBC) {
			const auto &sbc = param->audio_cfg.mcc.cie.sbc_info;
			const int rate = sbc.samp_freq & ESP_A2D_SBC_CIE_SF_48K ? 48000
				: sbc.samp_freq & ESP_A2D_SBC_CIE_SF_44K ? 44100
				: sbc.samp_freq & ESP_A2D_SBC_CIE_SF_32K ? 32000 : 16000;
			stopStream();
			music.setFormat(rate, sbc.ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO ? 1 : 2);
		}
		break;
	case ESP_A2D_PROF_STATE_EVT:
		if (param->a2d_prof_stat.init_state == ESP_A2D_DEINIT_SUCCESS) xSemaphoreGive(profileEnded);
		break;
	default:
		break;
	}
}

// ---- Titles and keys (AVRCP controller) ----

void requestTitles()
{
	esp_avrc_ct_send_metadata_cmd(nextLabel(), ESP_AVRC_MD_ATTR_TITLE | ESP_AVRC_MD_ATTR_ARTIST | ESP_AVRC_MD_ATTR_ALBUM);
}

void askForTrackChanges()
{
	if (esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &phoneNotifies, ESP_AVRC_RN_TRACK_CHANGE))
		esp_avrc_ct_send_register_notification_cmd(nextLabel(), ESP_AVRC_RN_TRACK_CHANGE, 0);
}

void onControllerEvent(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
	switch (event) {
	case ESP_AVRC_CT_CONNECTION_STATE_EVT:
		change([&] { controllable = param->conn_stat.connected; });
		if (param->conn_stat.connected) esp_avrc_ct_send_get_rn_capabilities_cmd(nextLabel());
		else phoneNotifies.bits = 0;
		break;
	case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
		phoneNotifies.bits = param->get_rn_caps_rsp.evt_set.bits;
		askForTrackChanges();
		requestTitles();
		break;
	case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
		// A notification comes once per request.
		if (param->change_ntf.event_id == ESP_AVRC_RN_TRACK_CHANGE) {
			askForTrackChanges();
			requestTitles();
		}
		break;
	case ESP_AVRC_CT_METADATA_RSP_EVT: {
		const auto &reply = param->meta_rsp;
		const Text which = reply.attr_id == ESP_AVRC_MD_ATTR_TITLE ? Text::Title
			: reply.attr_id == ESP_AVRC_MD_ATTR_ARTIST ? Text::Artist : Text::Album;
		change([&] {
			if (reply.attr_text && reply.attr_length > 0)
				text(which).assign(reinterpret_cast<const char *>(reply.attr_text), reply.attr_length);
			else
				text(which).clear();
		});
		break;
	}
	default:
		break;
	}
}

// ---- Volume (AVRCP target) ----

void onVolumeEvent(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param)
{
	switch (event) {
	case ESP_AVRC_TG_CONNECTION_STATE_EVT:
		if (!param->conn_stat.connected) change([] { phoneWantsVolume = false; });
		break;
	case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT: {
		const int percent = percentOf(param->set_abs_vol.volume);
		AudioSystem::setVolume(percent);
		change([&] {
			absoluteVolume = param->set_abs_vol.volume;
			status.volume = percent;
		});
		break;
	}
	case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
		if (param->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE) {
			esp_avrc_rn_param_t reply = {};
			change([&] {
				phoneWantsVolume = true;
				reply.volume = absoluteVolume;
			});
			esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_INTERIM, &reply);
		}
		break;
	default:
		break;
	}
}

// ---- Pairing ----

void onPairingEvent(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
	switch (event) {
	case ESP_BT_GAP_AUTH_CMPL_EVT:
		if (param->auth_cmpl.stat != ESP_BT_STATUS_SUCCESS) ESP_LOGW(kTag, "pairing failed: %d", param->auth_cmpl.stat);
		break;
	case ESP_BT_GAP_CFM_REQ_EVT:
		esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
		break;
	case ESP_BT_GAP_READ_REMOTE_NAME_EVT:
		if (param->read_rmt_name.stat == ESP_BT_STATUS_SUCCESS) {
			change([&] { text(Text::Device) = reinterpret_cast<const char *>(param->read_rmt_name.rmt_name); });
		}
		break;
	default:
		break;
	}
}

// ---- Start and stop ----

bool check(const char *step, esp_err_t err)
{
	if (err == ESP_OK) return true;
	ESP_LOGE(kTag, "%s: %s", step, esp_err_to_name(err));
	return false;
}

void takeDown()
{
	if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_ENABLED) {
		esp_bt_gap_set_scan_mode(ESP_BT_NON_CONNECTABLE, ESP_BT_NON_DISCOVERABLE);
		esp_avrc_ct_deinit();
		esp_avrc_tg_deinit();
		xSemaphoreTake(profileEnded, 0);
		if (esp_a2d_sink_deinit() == ESP_OK) xSemaphoreTake(profileEnded, pdMS_TO_TICKS(2000));
		esp_bluedroid_disable();
	}
	if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_INITIALIZED) esp_bluedroid_deinit();
	if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_ENABLED) esp_bt_controller_disable();
	if (esp_bt_controller_get_status() == ESP_BT_CONTROLLER_STATUS_INITED) esp_bt_controller_deinit();
	stopStream();
}

bool bringUp(const std::string &name)
{
	esp_bt_controller_config_t controller = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
	esp_bluedroid_config_t host = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
	if (!check("controller init", esp_bt_controller_init(&controller)) ||
		!check("controller enable", esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT)) ||
		!check("host init", esp_bluedroid_init_with_cfg(&host)) || !check("host enable", esp_bluedroid_enable()))
		return false;

	// No screen or keys for pairing as far as the phone is concerned: it pairs on
	// a tap. A phone too old for that is asked for the usual 1234.
	esp_bt_io_cap_t capability = ESP_BT_IO_CAP_NONE;
	esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &capability, sizeof(capability));
	esp_bt_pin_code_t pin = {'1', '2', '3', '4'};
	esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, 4, pin);

	esp_avrc_rn_evt_cap_mask_t notifies = {};
	esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &notifies, ESP_AVRC_RN_VOLUME_CHANGE);
	return check("device name", esp_bt_gap_set_device_name(name.c_str())) &&
		check("pairing callback", esp_bt_gap_register_callback(onPairingEvent)) &&
		check("controls callback", esp_avrc_ct_register_callback(onControllerEvent)) &&
		check("controls", esp_avrc_ct_init()) &&
		check("volume callback", esp_avrc_tg_register_callback(onVolumeEvent)) &&
		check("volume", esp_avrc_tg_init()) &&
		check("volume notifications", esp_avrc_tg_set_rn_evt_cap(&notifies)) &&
		check("music callback", esp_a2d_register_callback(onMusicEvent)) &&
		check("music", esp_a2d_sink_init()) &&
		check("music data", esp_a2d_sink_register_data_callback(onMusic)) &&
		check("visibility", esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE));
}

// Bluetooth reads its calibration and pairings from flash, out of reach of a
// PSRAM stack.
bool onInternalStack(const std::function<void()> &action)
{
	try {
		gea::platform::onInternalStack(action, 8192);
		return true;
	} catch (const std::exception &error) {
		ESP_LOGE(kTag, "%s", error.what());
		return false;
	}
}
}  // namespace

extern "C" bool gea_bluetooth_speaker_start(const std::string &name)
{
	{
		std::lock_guard<std::mutex> guard(lock);
		if (status.running) return true;
	}
	if (!profileEnded) profileEnded = xSemaphoreCreateBinary();
	if (!profileEnded || !music.allocate()) return false;
	change([] {
		status.volume = AudioSystem::volume();
		absoluteVolume = (status.volume * 127 + 50) / 100;
		status.running = true;
	});
	bool started = false;
	onInternalStack([&] {
		started = bringUp(name);
		if (!started) takeDown();
	});
	if (started) {
		ESP_LOGI(kTag, "visible as \"%s\"", name.c_str());
		return true;
	}
	music.release();
	change([] { status.running = false; });
	return false;
}

extern "C" void gea_bluetooth_speaker_stop()
{
	bool running = false;
	change([&] { running = std::exchange(status.running, false); });
	if (!running) return;
	onInternalStack(takeDown);
	music.release();
	change([] {
		status.connected = status.playing = false;
		controllable = phoneWantsVolume = false;
		for (auto &entry : texts) entry.clear();
	});
	ESP_LOGI(kTag, "stopped");
}

extern "C" void gea_bluetooth_speaker_status(Status *result)
{
	std::lock_guard<std::mutex> guard(lock);
	*result = status;
}

extern "C" void gea_bluetooth_speaker_text(Text which, std::string *result)
{
	std::lock_guard<std::mutex> guard(lock);
	*result = text(which);
}

extern "C" bool gea_bluetooth_speaker_command(Command command)
{
	{
		std::lock_guard<std::mutex> guard(lock);
		if (!controllable) return false;
	}
	const std::uint8_t key = command == Command::Play ? ESP_AVRC_PT_CMD_PLAY
		: command == Command::Pause ? ESP_AVRC_PT_CMD_PAUSE
		: command == Command::Next ? ESP_AVRC_PT_CMD_FORWARD : ESP_AVRC_PT_CMD_BACKWARD;
	return esp_avrc_ct_send_passthrough_cmd(nextLabel(), key, ESP_AVRC_PT_CMD_STATE_PRESSED) == ESP_OK &&
		esp_avrc_ct_send_passthrough_cmd(nextLabel(), key, ESP_AVRC_PT_CMD_STATE_RELEASED) == ESP_OK;
}

extern "C" void gea_bluetooth_speaker_set_volume(int percent)
{
	percent = std::clamp(percent, 0, 100);
	bool tell = false;
	esp_avrc_rn_param_t reply = {};
	change([&] {
		status.volume = percent;
		absoluteVolume = (percent * 127 + 50) / 100;
		reply.volume = absoluteVolume;
		tell = std::exchange(phoneWantsVolume, false);
	});
	AudioSystem::setVolume(percent);
	if (tell) esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, ESP_AVRC_RN_RSP_CHANGED, &reply);
}

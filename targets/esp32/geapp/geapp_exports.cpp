// SPDX-License-Identifier: GPL-3.0-only
#include "geapp_exports.h"

// Sized by the build from what Home's last link needed (home-exports.mjs
// sizeHomeTables); the defaults below cover the first link.
#if __has_include("geapp_table_capacity.h")
#include "geapp_table_capacity.h"
#endif

#ifndef GEA_GEAPP_EXPORTS_CAPACITY
#define GEA_GEAPP_EXPORTS_CAPACITY 32768
#endif
#ifndef GEA_GEAPP_LAYOUTS_CAPACITY
#define GEA_GEAPP_LAYOUTS_CAPACITY 40960
#endif

#include <cstring>

namespace gea::platform::geapp {

namespace {

struct ExportsTable {
	ExportsHeader header;
	ExportEntry entries[GEA_GEAPP_EXPORTS_CAPACITY];
};

struct LayoutsTable {
	ExportsHeader header;
	LayoutEntry entries[GEA_GEAPP_LAYOUTS_CAPACITY];
	std::uint8_t sharedFingerprint[32]{};
};

}  // namespace

}  // namespace gea::platform::geapp

// Both tables are filled after link by home-exports.mjs (beside this file),
// which finds them by these symbol names and checks the magic and capacity
// before writing.
extern "C" __attribute__((used, aligned(16), section(".rodata.gea_home_exports")))
const gea::platform::geapp::ExportsTable gea_home_exports = {
	{{'G', 'E', 'A', 'X', 'P', 'O', 'R', 'T'}, gea::platform::geapp::kExportsVersion, 0, GEA_GEAPP_EXPORTS_CAPACITY, 0},
	{},
};

extern "C" __attribute__((used, aligned(16), section(".rodata.gea_home_layouts")))
const gea::platform::geapp::LayoutsTable gea_home_layouts = {
	{{'G', 'E', 'A', 'L', 'A', 'Y', 'O', 'T'}, gea::platform::geapp::kExportsVersion, 0, GEA_GEAPP_LAYOUTS_CAPACITY, 0},
	{},
};

namespace gea::platform::geapp {

namespace {

// The compiler sees the tables' initializers (count 0); the build rewrites
// them after link. Read them through an opaque pointer so nothing folds.
const ExportsTable *table()
{
	const ExportsTable *result = &gea_home_exports;
	asm volatile("" : "+r"(result));
	return result;
}

const LayoutsTable *layouts()
{
	const LayoutsTable *result = &gea_home_layouts;
	asm volatile("" : "+r"(result));
	return result;
}

std::uint64_t joinHash(std::uint32_t low, std::uint32_t high) { return (static_cast<std::uint64_t>(high) << 32) | low; }

const ExportEntry *findExportEntry(std::uint64_t hash)
{
	const std::uint32_t count = exportCount();
	const ExportEntry *entries = table()->entries;
	std::uint32_t low = 0;
	std::uint32_t high = count;
	while (low < high) {
		const std::uint32_t middle = low + (high - low) / 2;
		if (entries[middle].hash < hash) low = middle + 1;
		else high = middle;
	}
	return low < count && entries[low].hash == hash ? &entries[low] : nullptr;
}

// The firmware's digest for the layout `hash`, or 0 when it has none.
std::uint32_t layoutDigest(std::uint64_t hash)
{
	const std::uint32_t count = layoutCount();
	const LayoutEntry *entries = layouts()->entries;
	std::uint32_t low = 0, high = count;
	while (low < high) {
		const std::uint32_t middle = low + (high - low) / 2;
		if (joinHash(entries[middle].hashLow, entries[middle].hashHigh) < hash) low = middle + 1;
		else high = middle;
	}
	return low < count && joinHash(entries[low].hashLow, entries[low].hashHigh) == hash ? entries[low].digest : 0;
}

}  // namespace

std::uint32_t exportCount()
{
	const ExportsTable *exports = table();
	for (std::size_t i = 0; i < sizeof(kExportsMagic); ++i)
		if (exports->header.magic[i] != kExportsMagic[i]) return 0;
	if (exports->header.version != kExportsVersion) return 0;
	return exports->header.count <= exports->header.capacity ? exports->header.count : 0;
}

std::uint32_t layoutCount()
{
	const LayoutsTable *table = layouts();
	if (std::memcmp(table->header.magic, kLayoutsMagic, sizeof(kLayoutsMagic)) != 0) return 0;
	if (table->header.version != kExportsVersion) return 0;
	return table->header.count <= table->header.capacity ? table->header.count : 0;
}

std::uintptr_t findExport(const char *name)
{
	return geapp_find_export_id_v1(exportHash(name));
}

extern "C" std::uintptr_t geapp_find_export_id_v1(std::uint64_t id)
{
	const ExportEntry *entry = findExportEntry(id);
	return entry ? entry->address : 0;
}

// The SDK detects the offset-only relative relocation format by this
// alias. Older packagers still see the original symbol-ID capability.
#if defined(__XTENSA__)
extern "C" std::uintptr_t geapp_find_export_id_v2(std::uint64_t) __attribute__((alias("geapp_find_export_id_v1")));
extern "C" std::uintptr_t geapp_find_export_id_v3(std::uint64_t) __attribute__((alias("geapp_find_export_id_v1")));
#endif

bool checkProgramAbi(const void *data, std::size_t size, std::string &error)
{
	constexpr char kMagic[8] = {'G', 'E', 'A', 'P', 'P', 'A', 'B', 'I'};
	constexpr std::size_t kHeader = 24, kEntry = 12;
	const auto *bytes = static_cast<const std::uint8_t *>(data);
	const auto word = [&](std::size_t at) {
		std::uint32_t value;
		std::memcpy(&value, bytes + at, sizeof(value));
		return value;
	};
	if (!data || size < kHeader || std::memcmp(bytes, kMagic, sizeof(kMagic)) != 0 || (word(8) != 1 && word(8) != 2)) {
		error = "it carries no record of what it was compiled against; rebuild it for this firmware";
		return false;
	}
	const std::uint32_t layoutsInProgram = word(12), signaturesInProgram = word(16);
	const bool shared = word(8) == 2;
	const std::size_t header = kHeader + (shared ? 32 : 0);
	if (size < header || (size - header) % kEntry ||
	    static_cast<std::uint64_t>(layoutsInProgram) + signaturesInProgram != (size - header) / kEntry) {
		error = "its record of what it was compiled against is damaged; reinstall it";
		return false;
	}
	if (layoutCount() == 0) {
		error = "this firmware has no type layout table; rebuild Home";
		return false;
	}
	if (shared) {
		const auto &fingerprint = layouts()->sharedFingerprint;
		constexpr std::uint8_t empty[32]{};
		if (std::memcmp(fingerprint, empty, sizeof(empty)) == 0 ||
		    std::memcmp(bytes + kHeader, fingerprint, sizeof(fingerprint)) != 0) {
			error = "its shared type layouts differ from this firmware; rebuild it for this firmware";
			return false;
		}
	}
	std::uint32_t layoutsDiffer = 0, signaturesDiffer = 0;
	for (std::uint32_t i = 0; i < layoutsInProgram + signaturesInProgram; ++i) {
		const std::size_t at = header + static_cast<std::size_t>(i) * kEntry;
		const std::uint64_t hash = joinHash(word(at), word(at + 4));
		const std::uint32_t digest = word(at + 8);
		if (i < layoutsInProgram) {
			const std::uint32_t ours = layoutDigest(hash);
			if (ours != 0 && ours != digest) ++layoutsDiffer;
		} else if (const ExportEntry *entry = findExportEntry(hash)) {
			if (entry->signature != 0 && entry->signature != digest) ++signaturesDiffer;
		}
	}
	if (layoutsDiffer == 0 && signaturesDiffer == 0) return true;
	error = "it was compiled against a different firmware (" + std::to_string(layoutsDiffer) + " type layouts and " +
	        std::to_string(signaturesDiffer) + " function signatures changed); rebuild it for this firmware";
	return false;
}

}  // namespace gea::platform::geapp

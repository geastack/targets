// newlib (the arm-none-eabi toolchain's libc) ships no __aeabi_read_tp, so the
// runtime's `thread_local`s fail to link. memmap_gea.ld lays out the linked TLS
// segment (.tdata, copied with .data, then .tbss) and its thread pointer. That
// block is the main thread's; each cooperative thread (gea_cooperative_threads
// .cpp) gets its own and switches `gea_tls_current` to it. The render worker
// on core1 touches no thread_local state.

// Pico supplies its own startup code instead of crtbegin.o. Arm GNU 14's
// prebuilt libstdc++ still registers static destructors against this handle,
// even when the app is built with -fno-use-cxa-atexit. There is one program
// image. A toolchain-provided definition takes precedence.
__attribute__((weak, visibility("hidden"))) void *__dso_handle;

extern char __gea_tls_thread_pointer[];

void *gea_tls_current = __gea_tls_thread_pointer;

// Naked: the EABI requires every register but r0 to survive this call.
__attribute__((naked, used)) void *__aeabi_read_tp(void)
{
	__asm volatile(
		"ldr r0, =gea_tls_current\n"
		"ldr r0, [r0]\n"
		"bx lr\n");
}

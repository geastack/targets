// SPDX-License-Identifier: Apache-2.0
// First object of every .geapp program (the toolchain ships no crtbeginS).
//
// __dso_handle names the program to __cxa_atexit: Home's loader records the
// destructors a program registers against its own handle and runs them when
// the program unloads. Hidden, so each program has its own.
__attribute__((visibility("hidden"))) void *__dso_handle = &__dso_handle;

#ifdef __XTENSA__
// Xtensa GCC emits .ctors, whereas Home runs DT_INIT_ARRAY. The linker
// places crtbegin first and crtend last around the priority-sorted entries.
// Run them backwards, like GCC's crtstuff, while the loader owns the
// program's __cxa_atexit registrations. RISC-V already emits .init_array.
typedef void (*initializer)(void);
__asm__(".pushsection .ctors,\"aw\",@progbits\n"
        ".balign 4\n"
        ".hidden __geapp_ctors_start\n"
        "__geapp_ctors_start:\n"
        ".popsection");
extern initializer __geapp_ctors_start[] __attribute__((visibility("hidden")));
extern initializer __geapp_ctors_end[] __attribute__((visibility("hidden")));

static void run_constructors(void)
{
	for (initializer *p = __geapp_ctors_end; p != __geapp_ctors_start; )
		(*--p)();
}

__attribute__((used, section(".init_array"))) static initializer const init = run_constructors;
#endif

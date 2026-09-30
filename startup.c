#include <stdint.h>
#include <string.h>

extern int main(void);

/*---------------------------------------------------------------------------*/
extern char __bss_start[], __bss_end[], __sbss_start[], __sbss_end[];
extern char __data_start[], __data_end[], __data_source[];
extern void *__ctor_list, *__ctor_end;
/*---------------------------------------------------------------------------*/
static void
cinit_call_constructors(void)
{
    void **ctor;

    ctor = &__ctor_list;
    while (ctor != &__ctor_end) {
        void (*func)(void);

        func = (void (*)(void))(uintptr_t) * ctor;
        func();
        ctor++;
    }
}
/*---------------------------------------------------------------------------*/
__attribute__((section(".text.boot")))
int
_start(void)
{
    /* copy data */
    uintptr_t *src = (uintptr_t *)&__data_source;
    uintptr_t *dst = (uintptr_t *)&__data_start;
    uintptr_t *end = (uintptr_t *)&__data_end;

    if (src != dst) {
        while (dst != end) {
            *dst++ = *src++;
        }
    }

    /* clear bss */
    dst = (uintptr_t *)&__bss_start;
    end = (uintptr_t *)&__bss_end;

    while (dst < end) {
        *dst++ = 0;
    }

    dst = (uintptr_t *)&__sbss_start;
    end = (uintptr_t *)&__sbss_end;
    while (dst < end) {
        *dst++ = 0;
    }

    cinit_call_constructors();

    return main();
}
/*---------------------------------------------------------------------------*/

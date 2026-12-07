/* Definition of the bus class table (cart.h cart_bus_class), included by exactly one translation unit per program: cpu_state.c.
 * Plain C11. The table is filled from cart_bus_class_sys_ref, the same rules the per-access classifiers used. */
uint8_t cart_bus_class_sys[65536];

void cart_bus_class_init(void) {
    for (uint32_t a = 0; a < 65536u; a++)
        cart_bus_class_sys[a] = (uint8_t)cart_bus_class_sys_ref((uint16_t)a);
}

/* Fill the table before main where the toolchain runs initializers (anything else relies on the explicit calls). */
#if defined(_MSC_VER)
#pragma section(".CRT$XCU", read)
static void __cdecl cart_bus_class_autoinit(void) { cart_bus_class_init(); }
__declspec(allocate(".CRT$XCU")) void (__cdecl *cart_bus_class_autoinit_p)(void) = cart_bus_class_autoinit;
#elif defined(__GNUC__)
__attribute__((constructor)) static void cart_bus_class_autoinit(void) { cart_bus_class_init(); }
#endif

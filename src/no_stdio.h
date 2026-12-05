/* Included after stdio.h. With -DNO_STDIO every printf and fflush
   disappears, so nothing takes the JTAG or xSCOPE syscall. */
#ifdef NO_STDIO
#define printf(...) ((void)0)
#define fflush(...) ((void)0)
#endif

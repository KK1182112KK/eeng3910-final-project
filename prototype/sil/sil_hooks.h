/* Force-included into main.c only: the endless main loop also advances the
 * simulated clock, and main() is renamed so the bench can call it. */
int sil_tick(void);
#define main fw_main
#define while(c) while ((c) && sil_tick())

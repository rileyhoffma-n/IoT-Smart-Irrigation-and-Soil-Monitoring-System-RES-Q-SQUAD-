/* app_bench.h - bench-test application: ENS210 + soil-sensor raw/ticks over UART. */
#ifndef RESQ_APP_BENCH_H
#define RESQ_APP_BENCH_H
void bench_init(void);   /* call once, in main() USER CODE BEGIN 2 */
void bench_step(void);   /* call every loop, in main() USER CODE BEGIN 3 */
#endif

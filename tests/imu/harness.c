#include "imu.h"
int _fltused;
void *memset(void *out, int c, unsigned long long n)
{ unsigned char *p=out; while(n--) *p++=(unsigned char)c; return out; }
void *memcpy(void *out, const void *in, unsigned long long n)
{ unsigned char *p=out; const unsigned char *q=in; while(n--) *p++=*q++; return out; }
static USART_TypeDef uart5_regs;
UART_HandleTypeDef huart5 = {&uart5_regs};
static uint32_t tick, primask;
uint32_t HAL_GetTick(void) { return tick; }
uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask=1; }
void __set_PRIMASK(uint32_t p) { primask=p; }
void __DMB(void) {}
__declspec(dllexport) void test_reset(void)
{
    USART_TypeDef reset = {0};
    tick=primask=0;
    uart5_regs=reset;
    uart5_regs.CR1=USART_CR1_UE | USART_CR1_RE;
    IMU_Init();
}
__declspec(dllexport) void test_tick(uint32_t t) { tick=t; }
__declspec(dllexport) void test_feed(const uint8_t *p, uint32_t n)
{
    while(n--) {
        if (!(uart5_regs.CR1 & USART_CR1_RXNEIE)) return;
        uart5_regs.DR=*p++;
        uart5_regs.SR=USART_SR_RXNE;
        IMU_UART_IRQHandler();
    }
}
__declspec(dllexport) void test_error(uint32_t error, uint32_t byte_ready)
{
    uart5_regs.SR=error | (byte_ready ? USART_SR_RXNE : 0U);
    uart5_regs.DR=0x55U;
    IMU_UART_IRQHandler();
}
__declspec(dllexport) uint32_t test_receiver_enabled(void)
{
    return (uart5_regs.CR1 & USART_CR1_RXNEIE) && (uart5_regs.CR3 & USART_CR3_EIE);
}

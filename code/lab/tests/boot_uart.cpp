#include "../../pdb/boot/uart.h"
#include <cassert>
#include <cstdio>
uint32_t _mail[4];
int main(){
    constexpr uint32_t rx=USART_ISR_RXNE_RXFNE,tc=USART_ISR_TC;
    constexpr uint8_t data[]={0xd5};
    auto check=[](uint8_t flags,uint8_t echo,bool failure){
        timer.CNT.value=0xfffffff0;
        gpio.MODER=0xac;
        barrier=false;
        port.ISR=flags;
        port.RDR=echo;
        port.CR1=uart_enable;
        constexpr uint8_t bytes[]={0xd5};
        try {
            send_reply(bytes,1);
            assert(!failure && port.TDR==bytes[0]);
        } catch(reset_requested) {
            assert(failure && !port.CR1 && !(gpio.MODER&12) && barrier);
            assert(_mail[0]==enter_key && _mail[1]==~enter_key);
            assert(take_boot_request(RCC_CSR_SFTRSTF));
            assert(!take_boot_request(RCC_CSR_SFTRSTF));
        }
        assert(timer.CNT.value<1700);
    };
    check(rx|tc,data[0],false);
    check(tc,data[0],true);
    check(rx|tc,1,true);
    check(rx|tc|USART_ISR_FE,data[0],true);
    check(rx,data[0],true);
    puts("Boot UART normal, lost/bad echo, line error, TC timeout, wrap, reset and one-shot mailbox OK");
}

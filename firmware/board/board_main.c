/* Offline board adapter. TIM1 is the sole writer of nonzero power.
 * USART3/PB5 stop overrides the bridge immediately and fences in-flight work.
 * Payload RE and TIM claims do not touch the inactive USART TX registers. */
#include "stm32f1xx.h"
#include <stdbool.h>
#include <stdint.h>
#include "voice.h"
#ifndef V31_BOARD_CHAR
#error Specify profile
#endif
#if V31_BOARD_CHAR
#include "v310_char.h"
#else
#include "v31_control.h"
#include "v31_wire.h"
static V31WireRx decoder;
static V31WireObs mailbox[4];
static uint32_t stamps[4];
static volatile uint8_t head,tail;
V31Control g_v310_control;
/* Eight stop snapshots, overwritten only after eight later stops. No flash writes.
 * A pending request cancelled before arming does not belong to a completed run. */
typedef struct {
    uint32_t arm_no, arm_ms, stop_ms, rx_ms, evidence_ms, last_drive_ms;
    uint16_t source, seq, rx_fault16, voice_fault16;
    uint8_t start_kind, stop_kind, ctrl_reason, first_state, finish_source, turns;
    int16_t b_mm;
} RunStop;
typedef char run_stop_size[(sizeof(RunStop)==40)?1:-1];
volatile RunStop g_run_stops[8];
static volatile uint8_t start_kind;

#endif
#define BUTTON (1u<<5)
#define MPINS (15u<<12)
#define ERR (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)
#define DUTY_TOP 3600u
static volatile uint32_t ms,fence,slot_ms;
static volatile uint8_t active,pending_start,pending_stop,ready;
/* Preserve the STOP parser across revokes. Only an independently
 * framed START whose header was eligible in this epoch may arm. */
static volatile voice_parser_t voice;
static volatile uint8_t start_header;
static volatile uint8_t button_ready,pressed_ok;
static bool raw_button=true,deb_button=true;
static uint32_t bounce_at,pins,last_nonzero[2];
static int8_t prior_sign[2];
#if V31_BOARD_CHAR
static uint8_t next_profile=1u, coast_state;
static uint32_t coast_at;
#endif
typedef struct {
    uint32_t magic,ticks,drive_pairs,arm_count,revokes,rx_fault,voice_fault,
             bad_packets,frame_count,dwell_slots,overruns,last_stop_ms;
    uint16_t cnt_l,cnt_r;
    int16_t applied_l,applied_r;
    uint8_t reason,active,profile,bridge_mode;
    uint8_t first_ctrl_reason,first_ctrl_state;
    uint16_t first_stall_l,first_stall_r;
} BoardDiag;
volatile BoardDiag g_v310_board_diag;

static uint32_t lock(void){uint32_t p=__get_PRIMASK();__disable_irq();return p;}
static void unlock(uint32_t p){__set_PRIMASK(p);}
static void pin(GPIO_TypeDef *g,uint8_t n,uint32_t m){
    volatile uint32_t *cr=n<8u?&g->CRL:&g->CRH;
    uint32_t sh=4u*(n&7u); *cr=(*cr&~(15u<<sh))|(m<<sh);
}
static void pair(uint32_t a,uint32_t b){
    TIM2->CR1|=TIM_CR1_UDIS;TIM2->CCR1=a;TIM2->CCR2=b;
    TIM2->CR1&=~TIM_CR1_UDIS;TIM2->EGR=TIM_EGR_UG;
}
static void brake(void){
    if(ready){pair(0u,0u);GPIOB->BSRR=MPINS;pins=MPINS;__DSB();}
    g_v310_board_diag.applied_l=0;g_v310_board_diag.applied_r=0;g_v310_board_diag.bridge_mode=1;
}
enum { VOICE_STOP=1,PB5_STOP,VOICE_RX_ERROR,VISION_RX_ERROR,TICK_FAULT,POLICY,INTERNAL_DONE };
static void revoke(unsigned why){
    brake();
    if(active||pending_start){
#if !V31_BOARD_CHAR
        if(!g_v310_board_diag.first_ctrl_reason){
            g_v310_board_diag.first_ctrl_reason=g_v310_control.state==V31_STOPPED?g_v310_control.reason:((why==VOICE_STOP||why==PB5_STOP)?V31_STOP_USER:V31_OK);
            g_v310_board_diag.first_ctrl_state=g_v310_control.state==V31_STOPPED?g_v310_control.first_state:g_v310_control.state;
            g_v310_board_diag.first_stall_l=g_v310_control.stall_ms[0];
            g_v310_board_diag.first_stall_r=g_v310_control.stall_ms[1];
        }
        if(active){
            uint32_t n=g_v310_board_diag.arm_count;
            volatile RunStop *r=&g_run_stops[(n-1u)&7u];
            r->arm_no=0;
            r->arm_ms=g_v310_control.arm_ms; r->stop_ms=ms;
            r->rx_ms=g_v310_control.rx_ms; r->evidence_ms=g_v310_control.evidence_ms;
            r->last_drive_ms=(ms-last_nonzero[0]<ms-last_nonzero[1])?last_nonzero[0]:last_nonzero[1];
            r->source=g_v310_control.source; r->seq=g_v310_control.seq;
            r->rx_fault16=(uint16_t)g_v310_board_diag.rx_fault;
            r->voice_fault16=(uint16_t)g_v310_board_diag.voice_fault;
            r->start_kind=start_kind; r->stop_kind=(uint8_t)why;
            r->ctrl_reason=g_v310_board_diag.first_ctrl_reason;
            r->first_state=g_v310_board_diag.first_ctrl_state;
            r->finish_source=g_v310_control.finish_source;
            r->turns=g_v310_control.turn_pattern; r->b_mm=g_v310_control.b_est_mm;
            r->arm_no=n;
        }
#endif
        ++fence;++g_v310_board_diag.revokes;
        g_v310_board_diag.last_stop_ms=ms;g_v310_board_diag.reason=(uint8_t)why;
    }
    start_header=0;
    active=pending_start=0;pending_stop=1;button_ready=pressed_ok=0;
#if !V31_BOARD_CHAR
    tail=head;
#endif
}
static void fatal(void){__disable_irq();brake();for(;;){}}
void HardFault_Handler(void){fatal();}
void NMI_Handler(void){fatal();}
void MemManage_Handler(void){fatal();}
void BusFault_Handler(void){fatal();}
void UsageFault_Handler(void){fatal();}
void SysTick_Handler(void){
    ++ms;
    if(active && ms-slot_ms>=20u){uint32_t p=lock();if(active && ms-slot_ms>=20u)revoke(TICK_FAULT);unlock(p);}
}
static void request_start(uint8_t kind){
    if(!active&&!pending_stop&&!pending_start){
#if !V31_BOARD_CHAR
        start_kind=kind;
#else
        (void)kind;
#endif
        pending_start=1;
    }
}
static void voice_service(void){
    uint32_t f=USART3->SR;
    if(!(f&(USART_SR_RXNE|ERR)))return;
    uint8_t b=(uint8_t)USART3->DR;
    if(f&ERR){voice.at=0;++g_v310_board_diag.voice_fault;revoke(VOICE_RX_ERROR);}
    else{
        uint8_t cmd=voice_byte(&voice,b,ms);
        if(cmd==CMD_STOP)revoke(VOICE_STOP);
        else if(cmd==CMD_START && start_header)request_start(1);
        /* The shared parser may reuse a trailing AA for STOP. Never let
         * that same byte authorize START. A fresh AA resynchronizes. */
        if(cmd!=CMD_NONE || !voice.at)start_header=0;
        else if(voice.at==1u)start_header=(uint8_t)(!active&&!pending_stop&&!pending_start);
    }
}
void USART3_IRQHandler(void){uint32_t p=lock();voice_service();unlock(p);}
void EXTI9_5_IRQHandler(void){
    if(!(EXTI->PR&BUTTON))return;
    EXTI->PR=BUTTON;
    uint32_t p=lock();if(active||pending_start)revoke(PB5_STOP);unlock(p);
}
#if !V31_BOARD_CHAR
void USART2_IRQHandler(void){
    static uint32_t decoder_epoch;
    static uint8_t discard;
    uint32_t f=USART2->SR,epoch=fence;
    if(!(f&(USART_SR_RXNE|ERR)))return;
    uint8_t b=(uint8_t)USART2->DR;
    if(f&ERR){uint32_t p=lock();discard=1;decoder.n=decoder.discard=0;++g_v310_board_diag.rx_fault;revoke(VISION_RX_ERROR);unlock(p);return;}
    if(decoder_epoch!=epoch){decoder.n=decoder.discard=0;decoder_epoch=epoch;discard=1;}
    if(discard){if(!b)discard=0;return;}
    V31WireObs o;
    int r=v31_wire_feed(&decoder,b,&o);
    if(r<0){++g_v310_board_diag.bad_packets;return;}
    if(r==1){uint32_t p=lock();if(epoch==fence && active && !pending_stop){
        if((uint8_t)(head-tail)>=4u){++g_v310_board_diag.rx_fault;revoke(VISION_RX_ERROR);}
        else{mailbox[head&3u]=o;stamps[head&3u]=ms;++head;++g_v310_board_diag.frame_count;}
    }unlock(p);}
}
#endif
static void button_service(uint32_t now){
    bool down=(GPIOB->IDR&BUTTON)==0u;
    if(down!=raw_button){raw_button=down;bounce_at=now;}
    if(now-bounce_at<30u)return;
    if(!down){
        if(deb_button && pressed_ok)request_start(2);
        deb_button=false;pressed_ok=0;button_ready=1;
    }else if(!deb_button){
        deb_button=true;pressed_ok=button_ready&&!active&&!pending_stop;button_ready=0;
    }
}
static int sign(int x){return (x>0)-(x<0);}
static unsigned mag(int x){return (unsigned)(x<0?-x:x);}
static bool pending_fault(void){
    uint32_t sr=USART3->SR;
    if((sr&ERR)||((sr&USART_SR_RXNE)&&voice.at==4u && voice.cmd==CMD_STOP))voice_service();
#if !V31_BOARD_CHAR
    if(USART2->SR&ERR)USART2_IRQHandler();
#endif
    if(EXTI->PR&BUTTON){revoke(PB5_STOP);return true;}
    return pending_stop!=0u;
}
/* Called with IRQs held over integer validation, both directions and pair strobe only.
 * No pending byte veto. One complete 5 ms zero slot minimum before reverse. */
static void commit(uint32_t epoch,int16_t l,int16_t r,uint8_t stop){
        if(pending_fault()||!active||epoch!=fence){brake();return;}
#if V31_BOARD_CHAR
    if(stop==2u){
        /* TB6612 coast = both IN low AND PWM high, not zero duty H/H brake.
         * Only straight char may coast. One finite window per fresh start. */
        if(next_profile!=1u||g_v310_char_ring.state!=VCHAR_DRIVING||l||r||coast_state==2u||
           (coast_state && ms-coast_at>=50u)||(TIM1->SR&TIM_SR_UIF)){revoke(POLICY);return;}
        if(!coast_state){coast_state=1u;coast_at=ms;}
        pair(0,0);GPIOB->BSRR=MPINS<<16;pins=0;pair(DUTY_TOP,DUTY_TOP);
        g_v310_board_diag.applied_l=g_v310_board_diag.applied_r=0;
        g_v310_board_diag.bridge_mode=2;return;
    }
    if(coast_state==1u)coast_state=2u;
#endif
    if(stop||(!l&&!r)){brake();return;}
    if((TIM1->SR&TIM_SR_UIF)||mag(l)>(V31_BOARD_CHAR?650u:1000u)||mag(r)>(V31_BOARD_CHAR?650u:1000u)){
        revoke(POLICY);return;
    }
    int s[2]={sign(l),sign(r)};
    for(unsigned i=0;i<2u;i++)if(s[i] && prior_sign[i] && s[i]!=prior_sign[i] && ms-last_nonzero[i]<10u){
        ++g_v310_board_diag.dwell_slots;brake();return;
    }
    unsigned d=(unsigned)((s[0]>0?1:s[0]<0?2:3)|(s[1]>0?4:s[1]<0?8:12))<<12;
    if(d!=pins){pair(0,0);GPIOB->BSRR=((MPINS&~d)<<16)|d;pins=d;}
    pair(mag(l)*DUTY_TOP/1000u,mag(r)*DUTY_TOP/1000u);
    for(unsigned i=0;i<2u;i++)if(s[i]){prior_sign[i]=(int8_t)s[i];last_nonzero[i]=ms;}
    g_v310_board_diag.applied_l=l;g_v310_board_diag.applied_r=r;g_v310_board_diag.bridge_mode=0;++g_v310_board_diag.drive_pairs;
}
void TIM1_UP_IRQHandler(void){
    if(!(TIM1->SR&TIM_SR_UIF))return;
    TIM1->SR=(uint16_t)~TIM_SR_UIF;
    uint32_t start_cycles=DWT->CYCCNT,p=lock(),now=ms;
    uint16_t l=(uint16_t)TIM3->CNT,r=(uint16_t)TIM4->CNT;
    if(active && now-slot_ms>=20u){++g_v310_board_diag.overruns;revoke(TICK_FAULT);}
    slot_ms=now;
    uint8_t do_stop=pending_stop;
    pending_stop=0;
    button_service(now);
    uint8_t arm=pending_start;
    pending_start=0;
    if(arm){++fence;active=1;g_v310_board_diag.reason=0;
        g_v310_board_diag.first_ctrl_reason=g_v310_board_diag.first_ctrl_state=0;
        g_v310_board_diag.first_stall_l=g_v310_board_diag.first_stall_r=0;++g_v310_board_diag.arm_count;}
    uint32_t epoch=fence;
    uint8_t enabled=active;
#if !V31_BOARD_CHAR
    if(arm)tail=head;const bool got=tail!=head;V31WireObs o=mailbox[tail&3u];uint32_t stamp=stamps[tail&3u];if(got)++tail;
#endif
    unlock(p);
    int16_t pl=0,pr=0;uint8_t short_brake=1;
#if V31_BOARD_CHAR
    if(do_stop)v310_char_stop(now);
    if(arm)coast_state=0;
    if(arm && !v310_char_arm(next_profile,now,l,r)){p=lock();revoke(POLICY);unlock(p);enabled=0;}
    if(enabled)v310_char_tick(now,l,r,&pl,&pr,&short_brake);
#else
    if(do_stop && g_v310_control.state!=V31_STOPPED)v31_stop(&g_v310_control);
    if(arm)v31_arm(&g_v310_control,now);
    if(got && enabled){
        const V31Obs obs={o.source,o.seq,o.e_mm,o.psi_mrad,o.clear_mm,o.support,o.quality,o.flags,o.age_ms,o.wall_mrad};
        (void)v31_observe_slot(&g_v310_control,&obs,stamp,now);
    }
    v31_tick(&g_v310_control,now,l,r);
    pl=g_v310_control.pwm_l;pr=g_v310_control.pwm_r;short_brake=0;
#endif
    p=lock();
    if(DWT->CYCCNT-start_cycles>288000u||(TIM1->SR&TIM_SR_UIF)){++g_v310_board_diag.overruns;revoke(TICK_FAULT);}
    else commit(epoch,pl,pr,short_brake);
    int16_t applied_l=g_v310_board_diag.applied_l,applied_r=g_v310_board_diag.applied_r;
    uint8_t bridge_mode=g_v310_board_diag.bridge_mode;
    ++g_v310_board_diag.ticks;g_v310_board_diag.active=active;
    g_v310_board_diag.cnt_l=l;g_v310_board_diag.cnt_r=r;
#if !V31_BOARD_CHAR
    v31_applied(&g_v310_control,applied_l,applied_r,now);
    /* STOP is terminal: revoke this epoch and snapshot first_ctrl_reason before any queued rail. */
    if(active && g_v310_control.state==V31_STOPPED)revoke(g_v310_control.reason==V31_FINISH_STOP ? (unsigned)V31_FINISH_STOP : (unsigned)INTERNAL_DONE);
#endif
    unlock(p);
#if V31_BOARD_CHAR
    if(enabled){
        v310_char_commit(now,applied_l,applied_r,bridge_mode);
        p=lock();
        if(active && fence==epoch && g_v310_char_ring.state==VCHAR_FAULT){revoke(POLICY);}
        if(active && fence==epoch && v310_char_finished()){
            brake();active=0;++fence;next_profile=(uint8_t)(next_profile%3u+1u);
        }
        unlock(p);
    }
#else
    (void)applied_l;(void)applied_r;(void)bridge_mode;
#endif
    IWDG->KR=0xaaaau;
}

static void clocks(void)
{
    /* HSE 8 MHz, identical to the real board's prior validated clock tree. */
    RCC->CR |= RCC_CR_HSEON;
    uint32_t n=1000000u;
    while (!(RCC->CR & RCC_CR_HSERDY)) if(--n==0u)fatal();
    FLASH->ACR=FLASH_ACR_PRFTBE|FLASH_ACR_LATENCY_2;
    RCC->CFGR=RCC_CFGR_PPRE1_DIV2|RCC_CFGR_PLLSRC|RCC_CFGR_PLLMULL9;
    RCC->CR |= RCC_CR_PLLON;
    n=1000000u;
    while (!(RCC->CR & RCC_CR_PLLRDY)) if(--n==0u)fatal();
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    n=1000000u;
    while((RCC->CFGR&RCC_CFGR_SWS)!=RCC_CFGR_SWS_PLL) if(--n==0u)fatal();
    if(SysTick_Config(72000u))fatal();
    NVIC_SetPriority(SysTick_IRQn,1u);
}
static void encoder(TIM_TypeDef *tim)
{
    tim->CR1=0u;
    tim->PSC=0u;
    tim->ARR=65535u;
    tim->CCMR1=(1u<<0)|(3u<<4)|(1u<<8)|(3u<<12);
    tim->CCER=TIM_CCER_CC1E|TIM_CCER_CC2E;
    tim->SMCR=3u;
    tim->EGR=TIM_EGR_UG;
    tim->CR1=TIM_CR1_CEN;
}
static void uart_rx(USART_TypeDef *u,IRQn_Type irq,uint32_t prio)
{
    u->BRR=313u; /* PCLK1 36 MHz /115200 (rounding at 312.5). */
    u->CR3=USART_CR3_EIE;
    u->CR1=USART_CR1_RE|USART_CR1_RXNEIE|USART_CR1_UE;
    NVIC_SetPriority(irq,prio);
    NVIC_EnableIRQ(irq);
}
static void hw_init(void)
{
    RCC->APB2ENR|=RCC_APB2ENR_IOPAEN|RCC_APB2ENR_IOPBEN|RCC_APB2ENR_AFIOEN|RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;
    GPIOA->BSRR=3u<<16;pin(GPIOA,0u,2u);pin(GPIOA,1u,2u);
    GPIOB->BSRR=MPINS|BUTTON|(3u<<6)|(1u<<11);
    for(uint8_t i=12u;i<=15u;++i)pin(GPIOB,i,2u);
    clocks();
    AFIO->MAPR=(2u<<24); /* no JTAG, SWD retained; no remaps. */
    RCC->APB1ENR|=RCC_APB1ENR_TIM2EN|RCC_APB1ENR_TIM3EN|RCC_APB1ENR_TIM4EN|
                  RCC_APB1ENR_USART2EN|RCC_APB1ENR_USART3EN;
    (void)RCC->APB1ENR;
    TIM2->ARR=DUTY_TOP-1u;
    TIM2->CCMR1=(6u<<4)|(1u<<3)|(6u<<12)|(1u<<11);
    TIM2->CCER=TIM_CCER_CC1E|TIM_CCER_CC2E;
    TIM2->CR1=TIM_CR1_ARPE|TIM_CR1_CEN;
    ready=1;brake();
    pin(GPIOA,0u,10u);pin(GPIOA,1u,10u);
    GPIOA->BSRR=(3u<<6)|(1u<<3);
    pin(GPIOA,6u,8u);pin(GPIOA,7u,8u);
    pin(GPIOB,6u,8u);pin(GPIOB,7u,8u);
    encoder(TIM3);encoder(TIM4);
    pin(GPIOA,3u,8u);pin(GPIOB,11u,8u);pin(GPIOB,5u,8u);
    AFIO->EXTICR[1]=(1u<<4); /* EXTI5 = PB5. */
    EXTI->FTSR=BUTTON;
    EXTI->RTSR=0u;
    EXTI->PR=BUTTON;EXTI->IMR=BUTTON;
    NVIC_SetPriority(EXTI9_5_IRQn,0u);NVIC_EnableIRQ(EXTI9_5_IRQn);
    uart_rx(USART3,USART3_IRQn,0u);
#if !V31_BOARD_CHAR
    uart_rx(USART2,USART2_IRQn,2u);
#endif
    /* Independent watchdog; ~160 ms nominal, actual LSI tolerance not measured. */
    IWDG->KR=0x5555u;IWDG->PR=4u;IWDG->RLR=99u;
    IWDG->KR=0xccccu;IWDG->KR=0xaaaau;
}
int main(void){
    __disable_irq();hw_init();
    g_v310_board_diag.magic=0x31425350u;
    g_v310_board_diag.profile=V31_BOARD_CHAR?1u:2u;
#if V31_BOARD_CHAR
    v310_char_init();
#else
    v31_init(&g_v310_control,ms,(uint16_t)TIM3->CNT,(uint16_t)TIM4->CNT);
#endif
    CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;DWT->CYCCNT=0u;DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
    slot_ms=ms;
    TIM1->PSC=7199u;TIM1->ARR=49u;TIM1->EGR=TIM_EGR_UG;TIM1->SR=0u;
    TIM1->DIER=TIM_DIER_UIE;NVIC_SetPriority(TIM1_UP_IRQn,3u);NVIC_EnableIRQ(TIM1_UP_IRQn);
    TIM1->CR1=TIM_CR1_CEN;__enable_irq();for(;;)__WFI();
}
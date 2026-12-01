/* Desk OS isolated compile PoC: one-way status only, no key event subscription. */
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/sys/util.h>
#include <zmk/ble.h>
#include <zmk/keymap.h>
#include <zmk/hid_indicators.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include "cornix_status.h"

#define CX_UART DT_NODELABEL(uart0)
BUILD_ASSERT(DT_NODE_HAS_STATUS(CX_UART, okay), "UART0 must be enabled");
#if DT_HAS_CHOSEN(zephyr_console)
BUILD_ASSERT(!DT_SAME_NODE(CX_UART, DT_CHOSEN(zephyr_console)), "UART0 console conflict");
#endif
#if DT_HAS_CHOSEN(zmk_studio_rpc_uart)
BUILD_ASSERT(!DT_SAME_NODE(CX_UART, DT_CHOSEN(zmk_studio_rpc_uart)), "UART0 Studio conflict");
#endif
static const struct device *const port=DEVICE_DT_GET(CX_UART);
static struct k_spinlock battery_lock;
static uint8_t battery[2]={CX_UNKNOWN,CX_UNKNOWN};
static uint32_t updated[2];
static bool seen[2];
/* Source slots do not prove physical handedness. Keep LH/RH unknown until
 * actual binding is verified. Change only after a bench mapping test. */
#define CX_HAND_MAPPING_VERIFIED 0
static int battery_listener(const zmk_event_t *eh){
    const struct zmk_peripheral_battery_state_changed *e=as_zmk_peripheral_battery_state_changed(eh);
    if(e&&e->source<2){
        k_spinlock_key_t key=k_spin_lock(&battery_lock);
        battery[e->source]=e->state_of_charge<=100?e->state_of_charge:CX_UNKNOWN;
        updated[e->source]=k_uptime_get_32();seen[e->source]=true;
        k_spin_unlock(&battery_lock,key);
    }
    return ZMK_EV_EVENT_BUBBLE;
}
ZMK_LISTENER(deskos_battery,battery_listener);
ZMK_SUBSCRIPTION(deskos_battery,zmk_peripheral_battery_state_changed);

static void tx_thread(void *a,void *b,void *c){
    ARG_UNUSED(a);ARG_UNUSED(b);ARG_UNUSED(c);
    if(!device_is_ready(port))return;
    uint16_t seq=0;
    for(;;){
        struct cx_snapshot s={.seq=seq,.layer=CX_UNKNOWN,.profile=CX_UNKNOWN,
            .lh=CX_UNKNOWN,.rh=CX_UNKNOWN,.central=CX_UNKNOWN};
        uint8_t layer=zmk_keymap_highest_layer_active();
        if(layer<32)s.layer=layer;
        int p=zmk_ble_active_profile_index();
        if(p>=0&&p<5){
            s.profile=(uint8_t)p;
            if(zmk_ble_active_profile_is_connected())s.flags|=CX_HOST_CONNECTED;
            else if(zmk_ble_active_profile_is_open())s.flags|=CX_PROFILE_OPEN;
        }
        zmk_hid_indicators_t leds=zmk_hid_indicators_get_current_profile();
        if(leds&0x02)s.flags|=CX_CAPS;
        if(leds&0x04)s.flags|=CX_SCROLL;
        if(CX_HAND_MAPPING_VERIFIED){
            uint32_t now=k_uptime_get_32();
            k_spinlock_key_t key=k_spin_lock(&battery_lock);
            if(seen[0]&&(uint32_t)(now-updated[0])<180000)s.lh=battery[0];
            if(seen[1]&&(uint32_t)(now-updated[1])<180000)s.rh=battery[1];
            k_spin_unlock(&battery_lock,key);
        }
        uint8_t frame[CX_FRAME_SIZE];
        if(cx_encode(frame,&s)){
            /* Dedicated low-priority thread only. No polling in key events,
             * no RX path, no command parsing, no USB forwarding. */
            for(size_t i=0;i<sizeof frame;i++)uart_poll_out(port,frame[i]);
            seq++;
        }
        k_sleep(K_MSEC(250));
    }
}
K_THREAD_DEFINE(deskos_status_tx,1024,tx_thread,NULL,NULL,NULL,
                K_LOWEST_APPLICATION_THREAD_PRIO,0,1000);

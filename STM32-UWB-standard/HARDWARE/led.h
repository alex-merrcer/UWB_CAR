#ifndef __LED_H
#define __LED_H

typedef enum { LED1, LED2, LED3, LED_ALL } Led_TypeDef;

void LED_On(Led_TypeDef led);
void LED_Off(Led_TypeDef led);
void LED_Toggle(Led_TypeDef led);

/* Lowercase aliases for backward compatibility */
#define led_on(x)    LED_On(x)
#define led_off(x)   LED_Off(x)
#define led_toggle(x) LED_Toggle(x)

#endif

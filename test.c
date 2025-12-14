#include <main.h>
int16 count = 0; // Biến đếm phụ

#INT_TIMER0
void ngat_timer0() 
{
   set_timer0(6); // Tra bảng: Nạp 6
   count++;       // Tăng biến đếm
   
   if(count >= 1000) // Đủ 1000 lần 1ms = 1s
   {
      count = 0;
      output_toggle(PIN_B0); // Chớp tắt LED
   }
}

void main() 
{
   // Tra bảng: Prescaler 4 -> T0_DIV_4
   setup_timer_0(T0_INTERNAL | T0_DIV_4); 
   set_timer0(6); // Tra bảng
   
   enable_interrupts(INT_TIMER0);
   enable_interrupts(GLOBAL);
   
   while(TRUE);
}
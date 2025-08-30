
//Ускоряем АЦП
// #define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
// #define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
// //Ускоряем АЦП
// #include <OVS.h>
// OVS<2> ovs;
// #include "en_EN.h"

#include "utf8rus_P.h"
// #include "ru_RU.h"
#include <Adafruit_GFX.h>    // Core graphics library
#include <Adafruit_ST7789.h> // Hardware-specific library for ST7789
#include <SPI.h>             // Arduino SPI library
#define TFT_CS    10  // define chip select pin
#define TFT_DC     3  // define data/command pin
#define TFT_RST    17  // define reset pin, or set to -1 and connect to Arduino RESET pin
Adafruit_ST7789 tft = Adafruit_ST7789(TFT_CS, TFT_DC, TFT_RST);
#include <cppQueue.h>
cppQueue	q1(sizeof(0), 40, FIFO);
cppQueue	q2(sizeof(0), 100, FIFO, true);
// #define PROGR_VER "Program ver "

#include <EncButton.h>
EncButton enc(0, 19, 18);

// #define DRIVER_STEP_TIME 10 //Задержка между переключением состояния STEP ОТКЛЮЧЕНО В БИБЛИОТЕКЕ
#define GS_NO_ACCEL
// #include "GyverStepper2.h"
#include <AKStepper.h>
GStepper2<STEPPER2WIRE> stepper(1024, 2, 1);


#include <EEPROM.h>   // Работа с памятью
  
#define MODEL_VER "AFC201"
#define CONTROLLER_VER 1.2
#define PROGRAM_VER 1.3
#define SITE "ZEMEKRON.ru"

// Обьявление функций

void homing();                                  // Клибровка абсолютного нуля
void set_zero();                                // Установка нуля
void jumper_follow();                           // Прыжковый режим автофокуса
void full_follow();                             // Режим полного повторения поверхности
void fix_position();                            // Фиксированный режим
void filter_follow();                           // Режим с фильтрацией поверхности
void up_follow();                               // Режим Подьем вверх
void render_cursor(int, bool);                  // Отрисовка дисплея
void render_tube(float height);                 // Отрисока трубки
void render_menu();                             // Отрисовка неактивного меню
void clean_cursors();                           // Стирание всех курсоров
void render_info();                             // Отрисовка информации QR-кода
void render_setting_menu(int);                  // Отрисовка меню настроек
void render_setting_cursor(int, bool);          // Отрисовка курсор настроек
void clean_setting_cursor();                    // стирание курсора настроек
int get_average_queue_1(int item, bool clean);  // Добавление нового значения в 1 очередь, отдает среднее
void render_message(String, String);            // Отрисовка 2х строчного сообщения на дисплее
void measur_lower_point();                      // Замер z-min

// Переменные

const char* names[]  = {"", "UP", "FIX", "FULL" , "FILTER", "JUMPER" }; // Название пунктов меню
#define LIMIT (int16_t)(analogRead(A6))              // Концевик
#define OUT 4                               // Концевик
#define IN_2 digitalRead(15)                 // Вход 2 / Актуатор прышков в прыжковом режиме
#define IN_3 digitalRead(16)                 // Вход 3 / Бошка поднята когда нет работы 
bool debug = false;                       // Флаг отладочных сообщений на дисплей
int16_t max_height = 690;                 // Длинна хода трубки (в шагах). V1 -320 
int16_t step_zero_detail = 100;            // Высота от нуля детали до концевика в шагах
int16_t acp_zero_detail = 523;            // Значение лазера в нуле детали
#define LASER (int16_t)(analogRead(A0))   // Значение лазера
int16_t filter_LASER_value = 0;           // Модифицированное значение лазера для назначения новой абсолютной координаты
float k_step_acp = 1.08;                   // Коэффициент отношения шагов к лазеру
float k_step_mm = 17.3;                  // Коэффициент отношения шагов к мм
int16_t absolut_steps ;                   // Абсолютоное значение шагов для постоянного позиционировани
int8_t gister = 6;                           // Величина "гистерезиса" в реж FILTER
int8_t delay_down = 6;                       // Задержка опускания головы на ямах
int16_t z_min = 527;                          // Минимальный уровень ниже которого не опускаться (не падать в ямы)
bool z_min_switch = 1;                // флаг режима Z-min
int16_t jumper_ofset = 50;                  // Смещение сопла в режиме JUMPER
float focus_height = 7.0;                 // Инициализация высоты фокуса
int16_t speed = 2000;                         // Инициализация скорости автофокуса
bool menu_on = false;                     // Флаг наличия упраления менюшками
bool display_set_menu = false;            // Флаг наличия выеденного на дисплей меню настроек

int8_t menu_id = 0;
int8_t menu_level = 0;
int8_t item_select = 4;
int8_t seting_select = 0;
int8_t seting_cursor = 5;

bool message = false;    // Флаг наличия выведенного на экран сообщения

static uint32_t tmr_info_msg;  // Таймер стирания сообщения сообщения

// int last_laser = 0;   // Инициализация значения последних показаний лазерного датчика



void setup() {
  // первый запуск
  if (EEPROM.read(1) != 10) { // первый запуск
    EEPROM.write(1, 10);    // записали ключ
    EEPROM.put(2, speed); //Записываем значение скорости
    EEPROM.put(5, acp_zero_detail); //Записываем  значение лазерного датчика в нуле детали / int16_t - 2
    EEPROM.put(8, step_zero_detail); //Записываем  значение расстояния от нуля до трбки (детали) / int16_t - 2
    
    EEPROM.put(14, z_min_switch); //Записываем  флаг z-min-switch / bool - 1
    EEPROM.put(17, item_select); //
    EEPROM.put(20, focus_height); //Записываем  значение высоты фокуса
    EEPROM.put(28, delay_down);
    EEPROM.put(30, gister);
    EEPROM.put(32, max_height);
    EEPROM.put(36, k_step_mm); 
    EEPROM.put(42, k_step_acp);
    EEPROM.put(50, z_min);
    EEPROM.put(58, jumper_ofset);


  }
  if(!digitalRead(18)){ // Проверяем нажат ли энкодер
    debug = true;
  }
  EEPROM.get(2, speed); //Берем из памяти значение скорости
  EEPROM.get(5, acp_zero_detail); //Берем из памяти значение лазерного датчика в нуле детали
  EEPROM.get(8, step_zero_detail); //Берем из памяти значение расстояния от нуля до трбки (детали)
  EEPROM.get(50, z_min); //Берем из памяти значение z-min
  EEPROM.get(14, z_min_switch); //Берем из памяти флаг z-min-switch
  EEPROM.get(17, item_select); //Берем из памяти 
  EEPROM.get(20, focus_height); //Берем из памяти значение высоты фокуса
  EEPROM.get(28, delay_down);
  EEPROM.get(30, gister);
  EEPROM.get(32, max_height);
  EEPROM.get(36, k_step_mm); 
  EEPROM.get(42, k_step_acp);
  EEPROM.get(58, jumper_ofset);


  pinMode(OUT, OUTPUT);
  tft.init(240, 320);           // Инициализация
  tft.setRotation(1);           // Поворот дисплея
  tft.invertDisplay(0);         // Ночной режим
  tft.cp437(true);              // Символ буквы "Я"
  uint16_t time = millis();
  tft.fillScreen(0);            // Очистка экрана; цвет 0 = черный
  time = millis() - time;
  
  render_menu();     // отрисовываем меню
  render_cursor(menu_id, true); // отрисовываем курсор
  homing();
  if(step_zero_detail<=0){set_zero();}

  stepper.setAcceleration(0);
  stepper.setMaxSpeed(speed);
}

void homing() {
  digitalWrite(OUT, 1); //  Активируем выход OUT
  // int16_t timelimit = 0;
  if (LIMIT>50) {       // если концевик X не нажат
    
    stepper.setSpeed(500);       // ось Х, -10 шаг/сек
    while (LIMIT>50) {  // пока кнопка не нажата
      stepper.tick();               // крутим
      // timelimit +=1;
        // tft.fillRect(0, 160, 40, 20, 0);
        // tft.setCursor(0, 160);
        // tft.setTextSize(1);
        // tft.print(timelimit);
      
      // if(timelimit > 800) {
      //   render_message(utf8rus_P(ERROR_F01), "");
      //   return; }
    }
    // концевик сработал - покидаем цикл
    stepper.brake();                // тормозим, приехали
    }
    stepper.setCurrent(max_height);     // Указываем в качестве текущей координаты высоту хода трубки
  digitalWrite(OUT, 0); //  ДЕактивируем выход OUT
  }

void set_zero() { // Установка нуля поверхности
  digitalWrite(OUT, 1); //  Активируем выход OUT
  while (true) {  // пока не нажали на энкодер
      
      enc.tick();
      if (enc.press()) break; //При нажатии покидаем цикл
      if (enc.turn()) {       //Крутим энкодер
        stepper.setTarget((enc.dir()*(-2)), RELATIVE);
        if(stepper.getTarget() > max_height){
          stepper.setTarget(max_height, ABSOLUTE);
        }else if(stepper.getTarget() < 0){
          stepper.setTarget(0, ABSOLUTE);
        }
       }                                                          
      stepper.tick();               // крутим
    }
    tft.setTextSize(1);
    tft.fillRect(15, 160, 40, 20, 0);
    EEPROM.put(8, stepper.pos); // Записываем в память текущее положение двигателя(шаги) в нуле детали
    EEPROM.put(5, LASER);  // Записываем в память значение с лазерного датчика в нуле детали
    EEPROM.get(8, step_zero_detail); // Координаты детали в шагах
    EEPROM.get(5, acp_zero_detail); // Координаты детали в лазерах

    digitalWrite(OUT, 0); //  Дективируем выход OUT
}


void render_message(String msg1, String msg2){      // Рендер сообщения
  message = true;
  tmr_info_msg = millis();  // Обнуляем счетчик
  tft.fillRect(85, 80, 150, 60, ST77XX_BLACK); // Черный квадрат
  tft.drawRoundRect(85, 80, 150, 60, 5, ST77XX_DARKCYAN);
  tft.setCursor(110, 100);
  tft.print(msg1);
  tft.setCursor(110, 110);
  tft.print(msg2);
}

void render_info(){
  tft.fillRect(85, 30, 150, 120, ST77XX_BLACK); // Черный квадрат
  tft.drawRoundRect(85, 30, 150, 120, 5, ST77XX_GREEN); ;
  tft.setCursor(100, 50);
  tft.print(utf8rus_P(MODEL)); tft.print(MODEL_VER);
  tft.setCursor(100, 60);
  tft.print(utf8rus_P(CTRL_VER));tft.print(CONTROLLER_VER);
  tft.setCursor(100, 70);
  tft.print(utf8rus_P(PROGR_VER)); tft.print(CONTROLLER_VER);
  tft.setCursor(100, 90);
  tft.print(SITE); 
}

void render_setting_menu(int active_item){    // Отрисовка меню настроек
  display_set_menu = true;
  // 0 все меню
  switch (active_item){
  case 3:
    tft.fillRect(260, 75, 35, 9, ST77XX_BLACK);
    tft.setCursor(260, 75);
    tft.print(k_step_mm);
    return;
    break;
  case 4:
    tft.fillRect(260, 90, 35, 9, ST77XX_BLACK);
    tft.setCursor(260, 90);
    tft.print(k_step_acp);
    return;
    break;
  case 5:
    tft.fillRect(260, 105, 35, 9, ST77XX_BLACK);
    tft.setCursor(260, 105);
    tft.print(delay_down);
    return;
    break;
  case 6:
    tft.fillRect(260, 120, 35, 9, ST77XX_BLACK);
    tft.setCursor(260, 120);
    tft.print(gister);
    return;
    break;
  case 7:
    tft.fillRect(260, 135, 35, 9, ST77XX_BLACK);
    tft.setCursor(260, 135);
    tft.print(jumper_ofset);
    return;
    break;
  case 8:
    tft.fillRect(260, 150, 35, 9, ST77XX_BLACK);
    tft.setCursor(260, 150);
    tft.print(max_height);
    return;
    break;
  
  default:
    break;
  }
        tft.fillRect(85, 10, 220, 220, ST77XX_BLACK); // Черный квадрат
        tft.drawRoundRect(85, 10, 220, 220, 5, ST77XX_GREEN);
        
        // tft.drawBitmap(95, 35, image_data, 50, 40, ST77XX_DARKCYAN);
        tft.setCursor(100, 30);
        tft.print(utf8rus_P(F_CAL));
        tft.setCursor(100, 45);
        tft.print(utf8rus_P(Z_CAL));
        tft.setCursor(100, 60);
        tft.print("--------------------------------");

        tft.setCursor(100, 75);
        tft.print(utf8rus_P(K_HEIGHT));
        tft.setCursor(260, 75);
        tft.print(k_step_mm);

        tft.setCursor(100, 90);
        tft.print(utf8rus_P(K_ADC));
        tft.setCursor(260, 90);
        tft.print(k_step_acp);

        tft.setCursor(100, 105);
        tft.print(utf8rus_P(D_DALAY));
        tft.setCursor(260, 105);
        tft.print(delay_down);

        tft.setCursor(100, 120);
        tft.print(utf8rus_P(GISTER));
        tft.setCursor(260, 120);
        tft.print(gister);

        tft.setCursor(100, 135);
        tft.print(utf8rus_P(JUMP_OFFSET));
        tft.setCursor(260, 135);
        tft.print(jumper_ofset);

        tft.setCursor(100, 150);
        tft.print(utf8rus_P(MAX_HEIGHT));
        tft.setCursor(260, 150);
        tft.print(max_height);

        tft.setCursor(100, 165);
        tft.print(utf8rus_P(RES_SET));

        tft.setCursor(100, 180);
        tft.print("--------------------------------");

        tft.setCursor(100, 195);
        tft.print(utf8rus_P(EXIT));
        
}

void clean_setting_cursor(){
  tft.fillRect(92, 30, 5, 180, ST77XX_BLACK);
  tft.fillRect(260, 84, 30, 2, ST77XX_BLACK);
  tft.fillRect(260, 99, 30, 2, ST77XX_BLACK);
  tft.fillRect(260, 114, 30, 2, ST77XX_BLACK);
  tft.fillRect(260, 129, 30, 2, ST77XX_BLACK);
  tft.fillRect(260, 144, 30, 2, ST77XX_BLACK);
  tft.fillRect(260, 159, 30, 2, ST77XX_BLACK);
}

void render_setting_cursor(int cursor, bool active){ // Если active то курсор на цифрах
  switch (cursor){
    
    case 1:
      tft.fillRect(92, 30, 5, 170, ST77XX_BLACK);
      tft.fillRect(92, 30, 5, 7, ST77XX_GREEN);
      break;
    case 2:
      tft.fillRect(92, 30, 5, 170, ST77XX_BLACK);
      tft.fillRect(92, 45, 5, 7, ST77XX_GREEN);
      break;
    case 3:
      clean_setting_cursor();
      if(active){
        tft.fillRect(260, 84, 30, 2, ST77XX_GREEN);
      }else{
      tft.fillRect(92, 75, 5, 7, ST77XX_GREEN);
      }
      break;
    case 4:
      clean_setting_cursor();
      if(active){
        tft.fillRect(260, 99, 30, 2, ST77XX_GREEN);
      }else{
      tft.fillRect(92, 90, 5, 7, ST77XX_GREEN);
      }
      break;
    case 5:
      clean_setting_cursor();
      if(active){
        tft.fillRect(260, 114, 30, 2, ST77XX_GREEN);
      }else{
      tft.fillRect(92, 105, 5, 7, ST77XX_GREEN);
      }
      break;
    case 6:
      clean_setting_cursor();
      if(active){
        tft.fillRect(260, 129, 30, 2, ST77XX_GREEN);
      }else{
      tft.fillRect(92, 120, 5, 7, ST77XX_GREEN);
      }
      break;
    case 7:
      clean_setting_cursor();
      if(active){
        tft.fillRect(260, 144, 30, 2, ST77XX_GREEN);
      }else{
      tft.fillRect(92, 135, 5, 7, ST77XX_GREEN);
      }
      break;
    case 8:
      clean_setting_cursor();
      if(active){
        tft.fillRect(260, 159, 30, 2, ST77XX_GREEN);
      }else{
      tft.fillRect(92, 150, 5, 7, ST77XX_GREEN);
      }
      break;
    case 9:
      clean_setting_cursor();
      tft.fillRect(92, 165, 5, 7, ST77XX_GREEN);
      break;
    case 10:
      clean_setting_cursor();
      tft.fillRect(92, 195, 5, 7, ST77XX_GREEN);
      break;
    default:
      break;
}
}

void render_tube(float height){  //Отрисовка трубки
  if(!debug){
    if(height>20)height=20;
    int position = 67 - (height*5);
    int x=1;
      tft.fillTriangle(105, position+120+1, 215, position+120+1, 105+55, position+150+1, ST77XX_BLACK); //Закрашиваем сопло
    while(x<50){
      tft.drawFastVLine(110+x, position-80, 141, ST77XX_DARKCYAN);
      tft.drawFastVLine(210-x, position-80, 141, ST77XX_DARKCYAN);
      tft.drawFastVLine(100+x, position+60, 61, ST77XX_DARKCYAN);
      tft.drawFastVLine(220-x, position+60, 61, ST77XX_DARKCYAN);
      tft.drawLine(105+x, position+120, 105+55, position+150, ST77XX_DARKCYAN);
      tft.drawLine(215-x, position+120, 105+55, position+150, ST77XX_DARKCYAN);
      x*=2;
    }
    tft.drawFastHLine(100, position+60+1, 120, ST77XX_BLACK);    // Закрашиваем Горизонтальная
    tft.drawFastHLine(100, position+120+1, 120, ST77XX_BLACK);    // Закрашиваем Горизонтальная
    tft.drawFastHLine(100, position+60-1, 120, ST77XX_BLACK);    // Закрашиваем Горизонтальная
    tft.drawFastHLine(100, position+120-1, 120, ST77XX_BLACK);    // Закрашиваем Горизонтальная
    tft.drawFastHLine(100, position+60, 120, ST77XX_SILVER);    // Горизонтальная линия трубки
    tft.drawFastHLine(100, position+120, 120, ST77XX_SILVER);    // Горизонтальная линия трубки

    tft.drawFastHLine(75, 220, 170, ST77XX_SILVER);           // Земля
  }
}

void render_menu(){  // Отрисовка меню
  if(debug){
    tft.setTextColor(ST77XX_RED);
    tft.setTextSize(1);
    tft.setCursor(10, 5);
    tft.print("DEBUG");
  }

  int x = 1;
  int start_coord = 20;
  tft.setTextSize(1);
  tft.setTextColor(ST77XX_BLACK);
  

  while(x != 6){ // Отрисовка по очереди меню функций
    if(x == item_select){
      tft.fillRect(245, start_coord, 100, 25, ST77XX_GREEN);
    }else{
      tft.fillRect(245, start_coord, 100, 25, ST77XX_SILVER);
    }
    tft.setCursor(260, start_coord+9);
    tft.print(names[x]);                              // Массив с названиями вверху
    x+=1;
    start_coord += 40;
  }
  // INFO
  tft.fillRect(0, 20, 70, 25, ST77XX_SILVER);
  tft.setCursor(10, 28);
  tft.print(utf8rus_P(INFO));

  // Настройки
  tft.fillRect(0, 60, 70, 25, ST77XX_SILVER);
  tft.setCursor(10, 68);
  tft.print(utf8rus_P(SETTING));

  // Z-min
  tft.setTextSize(2);
  z_min_switch ? tft.fillRect(0, 100, 70, 25, ST77XX_GREEN) : tft.fillRect(0, 100, 70, 25, ST77XX_SILVER);
  tft.setCursor(15, 105);
  tft.print(z_min);
  tft.print("");
  tft.write(0x19); // Символ стрелка вниз
  tft.setTextSize(1);

  tft.setTextColor(ST77XX_WHITE);

  tft.setCursor(100, 170);
  tft.print(utf8rus_P(SPEED));
  tft.setCursor(190, 170);
  tft.print(utf8rus_P(HEIG));

  tft.setTextSize(2);
  
// Значение скорости
  tft.setCursor(100, 190);
  tft.print(speed/100);

  // Значение высоты
  tft.setCursor(180, 190);
  tft.print(focus_height); 
  tft.setTextSize(1);

  
}

void clean_cursors(){
  tft.fillRect(238, 20, 4, 190, ST77XX_BLACK); // Стираем сразу все курсоры режимов
  tft.fillRect(180, 213, 55, 3, ST77XX_BLACK); // Стираем курсоры скорости и высоты
  tft.fillRect(90, 213, 55, 3, ST77XX_BLACK); // Стираем курсоры скорости и высоты
  tft.fillRect(74, 20, 4, 110, ST77XX_BLACK); // Стираем курсоры INFO and SETTING
  // tft.fillRect(45, 120, 7, 25, ST77XX_BLACK); // Стираем курсоры Z-min и  
  // tft.fillRect(70, 120, 7, 25, ST77XX_BLACK);// Стираем курсоры Z-min-switch 
}

void render_cursor(int menu, bool active_item){ //Если 0 то просто отрисовка дисплея. Больше 0 - Отрисовка курсора, Если active_item = true Отрисовка активного пункта
  int x = 1;
  int start_coord = 20;
  switch (menu){
      case 0:
        render_tube(focus_height); //Отрисовка трубы
        render_menu();// отрисовка меню
        break;
      case 1:     // Если курсор на режимах автофокуса
      case 2:
      case 3:
      case 4:
      case 5:
          while(x != 6){ // Отрисовка по очереди меню функций
            if(x == menu){
              clean_cursors(); // Стираем все курсоры
              tft.fillRect(238, start_coord, 3, 25, ST77XX_GREEN);
            }
            x+=1;
            start_coord += 40;
          }
          break;
      case 6:               // Курсор высоты. Обновлям и скорость потому что двигается труба
          clean_cursors(); // Стираем все курсоры
          if(active_item){
            
              tft.fillRect(180, 190, 60, 15, ST77XX_BLACK);      // Стираем значение
              tft.setTextColor(ST77XX_WHITE);
              tft.setTextSize(2);
              tft.setCursor(180, 190);
              tft.print(focus_height);  //Устанавливаем новое значение

              tft.fillRect(100, 190, 23, 15, ST77XX_BLACK);      // Стираем значение
              tft.setTextColor(ST77XX_WHITE);
              tft.setCursor(100, 190);
              tft.print(speed/100);  //Устанавливаем новое значение
              tft.setTextSize(1);

              tft.setCursor(100, 170);
              tft.print(utf8rus_P(SPEED));
              tft.setCursor(190, 170);
              tft.print(utf8rus_P(HEIG));
          }
          tft.fillRect(180, 213, 55, 3, ST77XX_GREEN);      // Рисуем курсор
        break;
      case 7:               // Курсор скорости
          clean_cursors(); // Стираем все курсоры
          if(active_item){
              tft.fillRect(100, 190, 23, 15, ST77XX_BLACK);      // Стираем значение
              tft.setTextColor(ST77XX_WHITE);
              tft.setTextSize(2);
              tft.setCursor(100, 190);
              tft.print(speed/100);  //Устанавливаем новое значение
              tft.setTextSize(1);
          }
          tft.fillRect(90, 213, 55, 3, ST77XX_GREEN);      // Рисуем курсор
          
        break;
      case 8:
        clean_cursors(); // Стираем все курсоры
        tft.fillRect(74, 100, 3, 25, ST77XX_GREEN);
        break;
      // case 8:
      //   clean_cursors(); // Стираем все курсоры
      //   tft.fillRect(45, 120, 7, 25, ST77XX_GREEN);
        break;
      case 9:
        clean_cursors();               // Стираем все курсоры
        tft.fillRect(74, 60, 3, 25, ST77XX_GREEN);
        break;
      case 10:
        clean_cursors(); // Стираем все курсоры
        tft.fillRect(74, 20, 3, 25, ST77XX_GREEN);
        break;
      
      default:
        break;
  }
}

void measur_lower_point(){ // Замер z-min
  z_min = LASER;
  tft.setTextSize(2);
  int i = 0;
  while (i < 6) {
    i%2 == 0  ?tft.setTextColor(ST77XX_WHITE): tft.setTextColor(ST77XX_BLACK);
    delay(100);
    i+=1;
  

  

  z_min_switch ? tft.fillRect(0, 120, 70, 25, ST77XX_GREEN) : tft.fillRect(0, 120, 70, 25, ST77XX_SILVER);
  // tft.setTextColor(ST77XX_BLACK);
  tft.setCursor(15, 125);
  tft.print(z_min);
  tft.print("");
  tft.write(0x19); // Символ стрелка вниз
  }

  EEPROM.put(50, z_min);

  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(1);
}


int counter_1 =0;
int counter_2 =0;
int counter_3 =0;
int counter_4 =0;
int counter_5 =0;
static uint32_t tmr1;
static uint32_t tmr_fn;
static uint32_t tmr_q2_push;
static uint32_t tmr_menu;
static uint32_t tmr_filter;
bool step_flag = true;

// int laser_summ = 0; // Суммируются значения лазера для вычисления среднего
// float laser_avr;    // Усредненное


void loop() {
  // stepper.tick();
  enc.tick();

  if(enc.hold()){
    if(menu_level == 1 && menu_id == 7){
      
      if(z_min_switch){ // Поднимаем опускаем флаг z_min_switch и отрисовываем пункт
        z_min_switch=false;
      }else{
        z_min_switch=true; // Установка флага z_min_switsh
      }
      EEPROM.put(14, z_min_switch);
      render_menu();
      measur_lower_point();
    }
    if(menu_level==2 && seting_cursor ==9){ // Сброс настроек на заводские
      EEPROM.write(1, 0); // Сброс бита первой инициализации в настройках
      asm volatile("jmp 0x00"); // Перезагрузка

    }
    if(menu_level==2 && seting_cursor == 8){ //Настройка максимального хода трубы
      render_setting_cursor(seting_cursor, true);
      menu_level = 3;
    }
  }
  
  if (enc.press()) {       // Нажимаем енкодер
    tmr_menu = millis();   // Сброс счетчика выхода
    render_cursor(menu_id, true);  // Отображаем курсор при первом нажатии энкодера
    menu_on = true;
    switch(menu_level){   // Переходим по уровням меню
        case  0:
            // tmr_menu = millis(); // Обнулили счетчик
            menu_level = 1;
            break;
        case  1:                // Переходим на уровень ывыбора пунктов
            switch(menu_id){   // Курсор
              case  1:
                  item_select = menu_id; // Режим работы 1 (записывается в EPROM)
                  EEPROM.put(17, item_select);
                  render_menu();  // Отрисовываем меню с активным пунктом
                  break;
              case  2:
                  item_select = menu_id; // Режим работы 2 (записывается в EPROM)
                  EEPROM.put(17, item_select);
                  render_menu();  // Отрисовываем меню с активным пунктом
                  break;
              case  3:
                  item_select = menu_id; // Режим работы 3 (записывается в EPROM)
                  EEPROM.put(17, item_select);
                  render_menu();  // Отрисовываем меню с активным пунктом
                  break;
              case  4:
                  item_select = menu_id; // Режим работы 4 (записывается в EPROM)
                  EEPROM.put(17, item_select);
                  render_menu();  // Отрисовываем меню с активным пунктом
                  break;
              case  5:
                  item_select = menu_id; // Режим работы 4 (записывается в EPROM)
                  EEPROM.put(17, item_select);
                  render_menu();  // Отрисовываем меню с активным пунктом
                  break;
              case  6:   // Высота
                  ////// Подумать как регулировать высоту в режиме fix_mode
                  if(item_select == 1){ // Если установлен режим FIX то не даем регулировать высоту
                     render_message(utf8rus_P(FIX_ENABL), ""); // Выводим предупреждение
                  }else{
                    menu_level = 2;    // Переходим на уровень выше
                    seting_select = 1; // Регулировка высоты
                  }
                  
                  break;
              case  7:   // Скоорсть
                  menu_level = 2;    // Переходим на уровень выше
                  seting_select = 2; // Регулировка скорости
                  break;
              case  8:
                  if(z_min_switch){ // Поднимаем опускаем флаг z_min_switch и отрисовываем пункт
                    z_min_switch=false;
                  }else{
                    z_min_switch=true; // Установка флага z_min_switsh
                  }
                  render_menu();
                  EEPROM.update(14, z_min_switch);
                  break;
              case  9:
                  menu_level = 2;    // Переходим на уровень выше
                  seting_select = 3; // Меню настройки
                  render_setting_menu(0);  // Отрисовка Меню настройек
                  render_setting_cursor(seting_cursor, false);  // Отрисовка курсора 
                  break;
              case  10:
                  menu_level = 2;    // Переходим на уровень выше
                  seting_select = 4; // Информация
                  render_info();
                  break;
            }
            break;
            case  2:                   //menu_level Второй уровень меню
              if (seting_select == 1 || seting_select == 2){ 
                menu_level = 1;   //Выход из меню
              }
              if(seting_select == 3){         // меню настроек
              
                switch(seting_cursor){ // Сработает при нажатии в меню настроек
                  case  1: // seting_cursor  - Калибровка фокуса
                        homing();
                        tft.fillRect(85, 10, 220, 220, ST77XX_BLACK); // Стирам QR код
                        render_menu();     // отрисовываем меню
                        render_tube(focus_height);
                        render_message(utf8rus_P(TURN_MESSAGE_1), utf8rus_P(TURN_MESSAGE_2));
                        set_zero();
                        tft.fillRect(85, 10, 220, 220, ST77XX_BLACK); // Стирам QR код
                        render_menu();     // отрисовываем меню
                        render_tube(focus_height);
                        menu_level = 1;
                        render_message(utf8rus_P(F_CAL), "OK");
                    break;
                  case  2: // seting_cursor  - Калибровка нуля автофокуса
                        tft.fillRect(85, 10, 220, 220, ST77XX_BLACK); // Стирам QR код
                        render_menu();     // отрисовываем меню
                        render_tube(focus_height);    // Отрисовываем трубу
                        menu_level = 1;    // Переходим на уровень ниже
                        homing();
                        menu_level = 1;

                        render_message(utf8rus_P(Z_CAL), "OK");
                        
                    break;
                  case  3: // seting_cursor  - Коэфф шаг/мм
                    render_setting_cursor(seting_cursor, true);
                    menu_level = 3;
                    // Курсор на цыфры

                    break;
                  case  4: // seting_cursor  - Коэфф шаг/АЦП
                  render_setting_cursor(seting_cursor, true);
                    menu_level = 3;

                    break;
                  case  5: // seting_cursor -  Задержка перехода на новую поверхность реж FILTER
                  render_setting_cursor(seting_cursor, true);
                  menu_level = 3;

                    break;
                  case  6: // seting_cursor -  Гистереззис реж Filter
                    render_setting_cursor(seting_cursor, true);
                    menu_level = 3;

                    break;
                  case  7: // seting_cursor  - Z-min time
                    render_setting_cursor(seting_cursor, true);
                    menu_level = 3;

                    break;
                  case  8: // seting_cursor  - Величина хода трубки в шагах
                    // Обработка длинным нажатием

                    break;
                  case  9: // seting_cursor  - Сброс на заводские
                    //Обработка длинным нажатем

                    break;
                  case  10: // seting_cursor  - Выход
                      tft.fillRect(85, 10, 220, 220, ST77XX_BLACK); // Стирам QR код
                      render_menu();     // отрисовываем меню
                      render_tube(focus_height);    // Отрисовываем трубу
                      // render_cursor(menu_id, true); // отрисовываем курсор
                    
                      menu_level = 1;    // Переходим на уровень ниже
                    break;
                  default:
                    break;
                }
              }
              if(seting_select==4){  // Выход из меню ИНФО
                tft.fillRect(85, 30, 150, 120, ST77XX_BLACK); // Стирам QR код
                render_menu();     // отрисовываем меню
                render_tube(focus_height);    // Отрисовываем трубу
                menu_level = 1;    // Переходим на уровень ниже
              }
              break; 
            case  3: // menu_level 
                if(seting_cursor>2){
                  menu_level = 2;
                  render_setting_cursor(seting_cursor, false);
                }
                  // Курсор на надписи
              break; 
        default:
            break;
    }
  }


  if (enc.turn()) {         // Если есть вращение
    tmr_menu = millis();   // Сброс счетчика выхода
    menu_on = true;
    switch(menu_level){   // Переходим по уровням меню
      case  0:            // Если уровень меню 0 то ничего
          break;
      case  1:
        menu_id -= enc.dir() ;
        if(menu_id > 10){ menu_id = 1;}
        if(menu_id < 1){ menu_id = 10;}
        render_cursor(menu_id, 0);
        break;
      case  2:
        switch(seting_select){   // Курсор на одной из настроек
          case  1:                // Регулирумем высоту
              focus_height -= enc.dir()*0.1 ;
              // render_tube(focus_height); //Отрисовка трубы
              if(focus_height > 50){ focus_height = 50;}
              if(focus_height < 0){ focus_height = 0;}
              EEPROM.put(20, focus_height);
              render_tube(focus_height); //Отрисовка трубы
              render_cursor(menu_id, true); 
              break;
          case  2:  //setting_select Регулирумем скорость
              speed -= enc.dir()*300 ;
              if(speed > 6000){ speed = 6000;}
              if(speed < 1000){ speed = 1000;}
              EEPROM.put(2, speed);
              render_cursor(menu_id, true);   
              break;
          case  3: //setting_select Двигаем курсрор в меню настроек
              seting_cursor += enc.dir() ;
              if(seting_cursor > 10){ seting_cursor = 10;}
              if(seting_cursor < 1){ seting_cursor = 1;}
              render_setting_cursor(seting_cursor, false);  
              break;
          case  4: // setting_select
              // Инфо 
              break;
        }
          break;
        case  3: //menu_level Редактируем показатели меню SETTUNG
        switch(seting_cursor){ // Здесь крутим цифры меню настроек
          case  3: // seting_cursor  - Коэфф шаг/мм
            k_step_mm -= enc.dir()*0.1 ;
            if(k_step_mm > 20){ k_step_mm = 20;}
            if(k_step_mm < 10){ k_step_mm = 10;}
            EEPROM.put(36, k_step_mm);
            render_setting_menu(seting_cursor);
            break;
          case  4: // seting_cursor  - Коэфф шаг/АЦП
            k_step_acp -= enc.dir()*0.01 ;
            if(k_step_acp > 2){ k_step_acp = 2;}
            if(k_step_acp < 0){ k_step_acp = 0;}
            EEPROM.put(42, k_step_acp);
            render_setting_menu(seting_cursor);
            break;
          case  5: // seting_cursor -  Задержка перехода на новую поверхность реж FILTER
            delay_down -= enc.dir() ;
            if(delay_down > 20){ delay_down = 20;}
            if(delay_down < 1){ delay_down = 1;}
            EEPROM.put(28, delay_down);
            render_setting_menu(seting_cursor);
            break;
          case  6: // seting_cursor -  Гистереззис реж Filter
            gister -= enc.dir() ;
            if(gister > 20){ gister = 20;}
            if(gister < 2){ gister = 2;}
            EEPROM.put(30, gister);
            render_setting_menu(seting_cursor);
            break;
          case  7: // seting_cursor  - Z-min time
            jumper_ofset -= enc.dir()*10;
            if(jumper_ofset > max_height){ jumper_ofset = max_height;}
            if(jumper_ofset < 0){ jumper_ofset = 0;}
            EEPROM.put(58, jumper_ofset);
            render_setting_menu(seting_cursor);
            break;
          case  8: // seting_cursor  - Величина хода трубки в шагах
            max_height -= enc.dir() ;
            if(max_height > 700){max_height = 700;}
            if(max_height < 1){max_height = 1;}
            EEPROM.put(32, max_height);
            render_setting_menu(seting_cursor);
            break;
          case  9: // seting_cursor  - Сброс на заводские
              
            break;
          case  10: // seting_cursor  - Выход
              
            break;

          default:
            break;
        }
        // 
          break;
      default:
          break;
    }
  }

  if(message){
    if (millis() - tmr_info_msg > 4000) {   // Закрываем информ сообщ через 1 сек
      tft.fillRect(85, 80, 150, 60, ST77XX_BLACK); // Черный квадрат
      message = false;
      render_tube(focus_height);    // Отрисовываем трубу
    }
    
  }
  
  if (menu_on){
    if (millis() - tmr_menu >= 30000) {   // Выходим из всех меню по окончанию 30 сек
      menu_on = false;
      menu_level = 0;                     // Сброс уровня меню
      seting_select = 0;                  // Сброс выбора настроек
      clean_cursors();                    // Очистка курсора
      if(display_set_menu){
        display_set_menu = false;
        tft.fillRect(85, 10, 220, 220, ST77XX_BLACK);
        render_menu();     // отрисовываем меню
        render_tube(focus_height); 
        
      }
    }
  }

  if(IN_3){
    switch(item_select){
      case  1:
          up_follow();   //Поднять вверх
          break;
      case  2:
          fix_position();  //Фиксированная высота
          break;
      case  3:
          full_follow();  //Полное следование за поверхностью
          break;
      case  4:
          filter_follow();   //Фильтр неровностей
          break;
      case  5:
          jumper_follow();   //Прыжковый режим
          break;
      default:
          break;
    }
    
  }else{up_follow(); }  //Если лазер выключен, поднимаем вверх

////// Основной код вращения

stepper.setMaxSpeed(speed);
stepper.tick();

// // LASER здесь получаем модифицированным через один из режимов в качестве filter_LASER_value

int16_t delta_acp = filter_LASER_value - acp_zero_detail; // Вычисляем разницу между текущими показаниями лазера и его значением в нуле детали (в АЦП лазера)
float delta_step = delta_acp * k_step_acp; // Вычисляем разницу от нуля в шагах (умножаем на коэфф АЦП/ШАГ)
int16_t summ = step_zero_detail + delta_step + (focus_height * k_step_mm) ; // Вычисляем абсолютную координату в шагах

// Пояснение
//    РАЗНИЦА_В_АЦП = ТЕКУЩЕЕ_ЗНАЧЕНИЕ_ЛАЗЕРА - ЗНАЧЕНИЕ_ЛАЗЕРА_В_НУЛЕ_ДЕТАЛИ
//    РАЗНИЦА_В_ШАГАХ = РАЗНИЦА_В_АЦП * КОЭФФ_АЦП/ШАГ
//    АБС_КООРДИНАТА = ВЫСТОА_ОТ_0_дет_ДО_КОНЦЕВИКА_в_ШАГАХ + РАЗНИЦА_В_ШАГАХ_ОТ_0дет_ДО_ТЕКУЩЕГО_ПОЛОЖ + (ФОКУСНОЕ_РАССТ_В_ММ * КОЭФФ_ШАГ/ММ)

if(summ > max_height){
  absolut_steps = max_height;
}else if(summ < 0){
  absolut_steps = 0;
}
else if(abs(summ - absolut_steps) < 2 ){ // перенести в лууп и сравнивать с текущей позицией, можно уменьшать скорость если маленькое смещение
  absolut_steps = absolut_steps;
}
else{
  absolut_steps = summ;
}
stepper.setTarget(absolut_steps, ABSOLUTE);  

///////////
if (debug){ // Вывод в левом столбце
  if (millis() - tmr1 >= 1000) {
    tmr1 = millis();
    int y = 10;
    int x = 85;
    int16_t speed_xx;
    EEPROM.get(2, speed_xx);
    int16_t acp_zero_detail_xx;
    EEPROM.get(5, acp_zero_detail_xx);
    int16_t step_zero_detail_xx;
    EEPROM.get(8, step_zero_detail_xx);
    int16_t z_min_xx;
    EEPROM.get(50, z_min_xx);
    float focus_height_xx;
    EEPROM.get(20, focus_height_xx);
    int16_t max_height_xx;
    EEPROM.get(32, max_height_xx);
    float k_step_mm_xx;
    EEPROM.get(36, k_step_mm_xx);
    float k_step_acp_xx;
    EEPROM.get(42, k_step_acp_xx);
    

    tft.fillRect(80, 10, 155, 160, ST77XX_BLACK);
    tft.setCursor(x, y); tft.print("LIMIT:   "); tft.print(LIMIT);
    tft.setCursor(x, y+=10); tft.print("IN_2:   "); tft.print(IN_2);
    tft.setCursor(x, y+=10); tft.print("IN_3:   "); tft.print(IN_3);
    tft.setCursor(x, y+=10); tft.print("step.pos:   "); tft.print(stepper.pos);
    // tft.setCursor(x, +=10); tft.print("speed:   "); tft.print(speed/100); tft.print(" "); tft.println(speed_xx/100); 
    // tft.setCursor(x, y+=10); tft.print("acp_zer: "); tft.print(acp_zero_detail); tft.print(" "); tft.println(acp_zero_detail_xx); 
    // tft.setCursor(x, y+=10); tft.print("step_ze: "); tft.print(step_zero_detail); tft.print(" "); tft.println(step_zero_detail_xx); 
    tft.setCursor(x, y+=10); tft.print("z_min:   "); tft.print(z_min); tft.print(" "); tft.println(z_min_xx); 
    tft.setCursor(x, y+=10); tft.print("z_min_s: "); tft.println(EEPROM.read(14));
    
    tft.setCursor(x, y+=10); tft.print("focus_h: "); tft.print(focus_height); tft.print(" "); tft.println(focus_height_xx); 
    tft.setCursor(x, y+=10); tft.print("max_hei: "); tft.print(max_height); tft.print(" "); tft.println(max_height_xx); 
    tft.setCursor(x, y+=10); tft.print("k_st_mm: "); tft.print(k_step_mm); tft.print(" "); tft.println(k_step_mm_xx); 
    tft.setCursor(x, y+=10); tft.print("k_st_ac: "); tft.print(k_step_acp); tft.print(" "); tft.println(k_step_acp_xx); 

  }
}

// if (debug){
//   if (millis() - tmr1 >= 1000) {
//     tmr1 = millis();
//     tft.fillRect(80, 5, 155, 170, ST77XX_BLACK); // Черный квадрат
//     tft.drawRoundRect(80, 5, 155, 170, 5, ST77XX_GREEN);
//     // tft.setCursor(90, 10);
//     // tft.print("menu_level: ");
//     // tft.println(menu_level);
//     // tft.setCursor(90, 20);
//     // tft.print("menu_id: ");
//     // tft.println(menu_id);
//     // tft.setCursor(90, 30);
//     // tft.print("item_select: ");
//     // tft.println(item_select);
//     // tft.setCursor(90, 40);
//     // tft.print("seting_select: ");
//     // tft.println(seting_select);
//     // tft.setCursor(90, 50);
//     // tft.print("seting_cursor: ");
//     // tft.println(seting_cursor);
//     // tft.setCursor(90, 50);
//     // tft.print("message: ");
//     // tft.println(message);
//     // tft.setCursor(90, 60);
//     // tft.print("z_min_switch: ");
//     // tft.println(z_min_switch);

    
//     tft.setCursor(90, 10);
//     tft.print("Laser: ");
//     tft.println(LASER);
//     tft.setCursor(90, 20);
//     tft.print("step.pos: ");
//      tft.print(stepper.pos);

//     tft.setCursor(90, 30);
//     tft.print("target: ");
//      tft.print(stepper.getTarget());
     
//     tft.setCursor(90, 40);
//     tft.print("limit: ");
//      tft.print(LIMIT);
//      tft.setCursor(90, 50);
//     // tft.print("IN_2: ");
//     //  tft.print(IN_2);
//     //  tft.setCursor(90, 60);
//     // tft.print("IN_3: ");
//     //  tft.print(IN_3);
//     //  tft.setCursor(90, 30);
//     //  tft.print("current: ");
//     //   tft.print(stepper.getCurrent());

    
//   //    tft.setCursor(90, 50);
//   //   tft.print("acp_zero_detail: ");
//   //    tft.print(acp_zero_detail);
//      tft.setCursor(90, 70);
//     tft.print("filter_laser_va: ");
//     tft.println(filter_LASER_value);
//     //  tft.setCursor(90, 70);
//     // tft.print("delta_acp: ");
//     //  tft.print(delta_acp);

//   //    tft.setCursor(90, 90);
//   //   tft.print("delta_step: ");
//   //    tft.print(delta_step);
//   //    tft.setCursor(90, 100);
//   //    tft.print("step_zero_detail: ");
//   //     tft.print(step_zero_detail);
//   //     tft.setCursor(90, 110);
//   //    tft.print("summ: ");
//   //     tft.print(summ);
//     //  tft.setCursor(90, 120);
//     // tft.print("absolut_steps: ");
//     //  tft.print(absolut_steps);
//   }
// }

    // if(last_laser > acp_zero_detail + focus_height+2){
    //   digitalWrite(18,LOW);
    //   if (micros() - tmr_step >= speed*10){
    //     tmr_step = micros();
    //     (step_flag) ? digitalWrite(16,HIGH): digitalWrite(16,LOW);
    //     step_flag = !step_flag;
    //   } 
    // }else if(last_laser < acp_zero_detail + focus_height-2){ 
    //   digitalWrite(18,HIGH);
    //   if (micros() - tmr_step >= speed*10){
    //     tmr_step = micros();
    //     (step_flag) ? digitalWrite(16,HIGH): digitalWrite(16,LOW);
    //     step_flag = !step_flag;
    //   } 
    // }
}

void jumper_follow(){  // Режим работы. Подьем при замыкании IN_2
  static bool first = true;
  static int16_t pos = stepper.pos;

  if(!IN_2){
    // запоминаем высоту и прибавляем 50
    if(first){
      pos = stepper.pos + jumper_ofset;
      if(pos>max_height){pos=max_height;}
    }
    stepper.setTarget(pos);
    first = false;

  }else{
    full_follow();
    first = true;
  }
}

void up_follow(){
  stepper.setTarget(max_height);
}


void fix_position() {             // Функция фиксированная высота
  if (millis() - tmr_fn >= 5) {
      tmr_fn = millis();
      
    }
}

void full_follow() {               //Функция полного следования за поверхностью
  int item = LASER;
  filter_LASER_value = get_average_queue_1(item, false);
  // filter_LASER_value += (item - filter_LASER_value) * 0.1;    // коэффициент фильтрации, 0.0-1.0
}

int get_average_queue_1(int item, bool clean){ // При int > 0 Добавляем значение в очередь если 0 то нет. Отдает среднее
  static int laser_summ = 0;
  float laser_avr = 0;

  if(clean){laser_summ = 0; q1.clean();} // Очистка очереди

  if(z_min_switch){             // Режим запрета опускания ниже уровня детали
    if(item < z_min ){
      item = z_min;
    }
    if(item > 1000){
      item = filter_LASER_value;
    }
  }
    uint16_t out;
    q1.push(&item);
      if(q1.isFull()){
        q1.pop(&out);
      }else{
        out = 0;
      }
      laser_summ += item;
      laser_summ -= out;
      laser_avr =  laser_summ/q1.getCount();

      // static uint32_t tmr_queue;
      // if (millis() - tmr_queue >= 100) {  // Выполняется каждые 100 милисекунд
      //   tmr_queue = millis();
      //     tft.fillRect(0, 200, 90, 20, 0);
      //     tft.setCursor(0, 200);
      //     tft.print("switch: ");
      //     tft.println(z_min_switch);
      //     tft.print("item: ");
      //     tft.println(item);
      //     tft.print("z-min: ");
      //     tft.println(z_min);
      // }
  return laser_avr;
}



void filter_follow() {   //Функция фильтр неровностей
  if (millis() - tmr_filter >= 0) {  // Выполняется каждые 100 милисекунд
    tmr_filter = millis();
    int laser = LASER;
    if(q1.isEmpty()){    // 1. Проверяем пуста ли очередь
      // tft.print("2 ");                                
      filter_LASER_value = get_average_queue_1(laser, 0);       // 2. Если пуста: Ставим в очередь, получаем среднее, ВЫХОДИМ
    }else{        
      // tft.print("3 ");                                       // 3. Если НЕ пуста:
      // if(laser - filter_LASER_value > (-1 * gister) && laser < 1000){    // 3. сравниваем датчик со средним значением 1 очереди 
      if(abs(laser - filter_LASER_value) < gister ){    // 3. сравниваем датчик со средним значением 1 очереди 
        // tft.print("4 "); 
        filter_LASER_value = get_average_queue_1(laser, 0);     // 4. Если меньше 3, Ставим в очередь, получаем среднее, ВЫХОДИМ
      }else{                                           // 5. Если болше 3, Проверяем наличие последнего значения во второй очереди
        // tft.print("5 "); 
        if(q2.isEmpty()){                   
          // tft.print("6 "); 
          q2.push(&laser);                       // 6. Если вторая очередь пуста ставим туда значение лазера и ВЫХОДИМ ( в loop остается последнее среднее знач)
        }else{
          // tft.print("7 "); 
          int latest;
          q2.peekPrevious(&latest);
          if(abs(latest - laser) > gister){      // 7. Если не пуста, Проверяем на сколько отличается LASER от последнего
            // tft.print("9 "); 
            q2.clean();
            q2.pop(&laser);               // 9. Если разница > 3, очищаем очередь, ставим в нее текущее значение лазера
          }else{                          //  Если разница < 3,
            // tft.print("8 "); 
            if (millis() - tmr_q2_push >= delay_down) {  // Выполняется каждые 100 милисекунд
              tmr_q2_push = millis();
              q2.push(&laser);                // 8. Добавляем в очередь значение лазера
            }
            if(q2.isFull()){                // 10. Проверяем не заполнилась ли
              // tft.print("11 "); //11.  Если полная Присваиваем значение лазера как новые данные двигателю
              filter_LASER_value = get_average_queue_1(laser, 1);             //11. Очищаем 1 очередь, и присваиваем новое значение
              q2.clean();
              // q1.push(&laser);               // Устанавливаем в первую очередь новое значение лазера
            }                             // 12. Если вторая очередь еще не заполнена ниче не делаем, ВЫХОДИМ ( в loop остается последнее среднее знач)
          }
        }
      }
    }
  }
  
}
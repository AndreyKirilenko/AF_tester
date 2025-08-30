/* Recode russian fonts from UTF-8 to Windows-1251 */
#include <Adafruit_GFX.h>
#define maxString 21



char target[maxString + 1] = "";

char *utf8rus_P(const char *source)
{
  char m[2] = { '0', '\0' };
  int j = 0;
  unsigned char n = 1;

  strcpy(target, "");

  while (1) {
    n = pgm_read_byte(source); source++;

    if (n >= 0xC0) {
      switch (n) {
        case 0xD0: {
          n = pgm_read_byte(source); source++;

          if (n == 0x81) { n = 0xA8; break; }
          if (n >= 0x90 && n <= 0xBF) n = n + 0x30;
          break;
        }
        case 0xD1: {
          n = pgm_read_byte(source); source++;

          if (n == 0x91) { n = 0xB8; break; }
          if (n >= 0x80 && n <= 0x8F) n = n + 0x70;
          break;
        }
      }
    }
    if (n == 0) break;

    m[0] = n; strcat(target, m);
    j++; if (j >= maxString) break;
  }
  return target;
}


const char SETTING[] PROGMEM = "НАСТРОЙКА";
const char INFO[] PROGMEM = "ИНФО";

const char FIX[] PROGMEM = "FIX";
const char FULL[] PROGMEM = "FOLLOW";
const char FILTER[] PROGMEM = "FILTER";

const char SPEED[] PROGMEM = "скорость";
const char HEIG[] PROGMEM = "высота";
//Setting menu
const char F_CAL[] PROGMEM = "КАЛИБРОВКА ФОКУСА";
const char Z_CAL[] PROGMEM = "КАЛИБРОВКА НУЛЯ";
const char K_HEIGHT[] PROGMEM = "КОЭФФ. ВЫСОТЫ";
const char K_ADC[] PROGMEM = "КОЭФФ. ADC";
const char D_DALAY[] PROGMEM = "ЗАДЕРЖКА ОПУСК. (FILTER)";
const char GISTER[] PROGMEM = "ГИСТЕРЕЗИС (FILTER)";
const char JUMP_OFFSET[] PROGMEM = "СЕЩЕНИЕ (JUMPER)";
const char MAX_HEIGHT[] PROGMEM = "МАКС. ХОД СОПЛА";
const char RES_SET[] PROGMEM = "СБРОС НАСТРОЕК";
const char EXIT[] PROGMEM = "ВЫХОД";
// Info
const char MODEL[] PROGMEM = "Model: ";
const char CTRL_VER[] PROGMEM = "Controller ver.: ";
const char PROGR_VER[] PROGMEM = "Program ver.: ";
// Messages
const char FIX_ENABL[] PROGMEM = "Отключите режим FIX";
const char TURN_MESSAGE_1[] PROGMEM = "Вращайте енкодер ";
const char TURN_MESSAGE_2[] PROGMEM = "нажмите для заверш.";
const char ERROR_F01[] PROGMEM = "ERROR_F01";
const char LIMIT_SWITCH[] PROGMEM = "Неисправность концевика.";

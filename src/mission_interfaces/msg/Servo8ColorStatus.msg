# Servo 8 renk kodu alicisinin yapisal diagnostik durumu.
# Bu mesaj yalnizca FC'den okunan cikisi raporlar; servo/RC komutu icermez.

std_msgs/Header header

uint16 servo8_pwm
uint8 decoded_color       # TargetColor sabitleri: 0 unknown, 1 red, 2 green, 3 black
string decoded_color_name # "red" / "green" / "black" / "unknown"
bool color_stable         # debounce tamamlandi mi
float32 message_age_ms    # son /mavros/rc/out mesajinin yasi; veri yoksa -1
bool valid                # mesaj taze, kanal mevcut ve renk araliginda mi
string status             # ok / debouncing / pwm_unknown / channel_missing / timeout

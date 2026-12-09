# Gorevin anlik durumu. mission_manager_node tarafindan /mission/state
# uzerinden TRANSIENT_LOCAL QoS ile yayinlanir; tum dugumler bunu dinleyip
# kendini o parkura gore aktif/pasif eder (gecis operator girisi olmadan olur).

# Durum makinesi (state machine) degerleri
uint8 STATE_BOOT=0        # MAVROS/GPS/sensor bekleniyor
uint8 STATE_READY=1       # gorev + hedef renk yuklu, START bekleniyor
uint8 STATE_PARKUR1=2     # nokta takip (WP1 -> WP4), kacis KAPALI
uint8 STATE_PARKUR2=3     # engelli nokta takip (WP4 -> WP5), kacis ACIK
uint8 STATE_PARKUR3=4     # kamikaze angajman (WP5 sonrasi)
uint8 STATE_DONE=5        # gorev tamam
uint8 STATE_EMERGENCY=6   # acil durdurma / kill
uint8 STATE_PARKUR2_FINISH_DETECTED=7
uint8 STATE_HOLD_OR_SAFE_PAUSE=8
uint8 STATE_PARKUR3_PRECHECK=9
uint8 STATE_PARKUR3_GUIDED_READY=10
uint8 STATE_PARKUR3_TRACKING=11
uint8 STATE_PARKUR3_TARGET_LOST=12
uint8 STATE_PARKUR3_FINISHED=13
uint8 STATE_DONE_HOLD=14
uint8 STATE_PARKUR3_SEARCH=15
uint8 STATE_PARKUR3_ALIGN=16
uint8 STATE_PARKUR3_ATTACK=17
uint8 STATE_PARKUR3_REACQUIRE=18
uint8 STATE_PARKUR3_TERMINAL_ATTACK=19
uint8 STATE_PARKUR3_IMPACT_CONFIRMED=20
uint8 STATE_PARKUR3_ABORT=21

std_msgs/Header header

uint8 state               # yukaridaki STATE_* sabitlerinden biri
uint8 parkur              # 0=hazir, 1, 2, 3
int32 current_wp          # su an hedeflenen waypoint sirasi (0-index)
int32 last_reached_wp     # MAVROS'tan ulasildigi bildirilen son WP (0-index)

bool avoidance_active     # engelden kacinma besleme aktif mi
bool kamikaze_active      # kamikaze mantigi aktif mi
bool armed                # arac arm durumda mi
string flight_mode        # MAVROS ucus modu (AUTO, GUIDED, HOLD...)
bool operator_override
bool motion_allowed
bool precheck_passed
string transition_reason

string info               # insan-okur durum aciklamasi

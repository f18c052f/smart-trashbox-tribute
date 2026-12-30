// robot.ino の変数のうち、取り出した関数が使う物（作り物の側で持つ）
Wheel wheels[3];
SpeedCtl spd[3];
int histI = 0;
uint32_t stopHoldUntil = 0;
float SN[3], CS[3], MINV[3][3], mmPerCount = 0;
Pose odo = {0, 0, 0, 0};
struct Cmd { uint8_t kind, kpos; } cur;
bool armed = true, cmdFresh = true, lockRest = false;
uint8_t curLevel = 0;
float tgtX = 0, tgtY = 0, vcx = 0, vcy = 0, vcw = 0, vFilt = 11.8, pwmScale = 1;
const uint8_t K_HOLD = 0, K_GOTO = 1;
bool canOutput() { return true; }
int brakeOut[3] = {0, 0, 0};
void applyOutput(const Wheel&, int, int) {}
void applyBrakeDuty(const Wheel& w, int p) { brakeOut[&w - wheels] = p; }

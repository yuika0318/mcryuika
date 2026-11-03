//------------------------------------------------------------------//
// Supported MCU:   RZ/A1H
// File Contents:   kit_kirokukai2021_gr_peach ｸﾛｽﾗｲﾝ,左右ﾊｰﾌﾗｲﾝあり版
// Version number:  Ver.1.00
// Date:            2020.09.08
// Copyright:       Renesas Electronics Corporation
//                 Hitachi Document Solutions Co., Ltd.
//                 宮崎県高等学校教育研究会　工業部会
//                 　　　マイコンカーラリー指導担当代表者会
//------------------------------------------------------------------//

//------------------------------------------------------------------//
// Include
//------------------------------------------------------------------//
#include "DisplayBace.h"
#include "Encoder.hpp"
#include "SdUsbConnect.h"
#include "UnbufferedSerial.h"
#include "image_process.h"
#include "iodefine.h"
#include "mbed.h"
#include <cstdio>
//------------------------------------------------------------------//
// Define
//------------------------------------------------------------------//
// Motor PWM cycle
#define MOTOR_PWM_CYCLE \
    33332 // Motor PWM periodai
          // 1ms    P0φ/1  = 0.03us
// Servo PWM cycle
#define SERVO_PWM_CYCLE \
    33332 // SERVO PWM period
          // 16ms   P0φ/16 = 0.48us
#define SERVO_CENTER \
    2763 // 3070        // 1.5ms / 0.48us - 1 = 3124   最初３０５０
// 値を足すと右　減らすと左
// 3100
#define HANDLE_STEP 18 // 1 degree value
// 舵角の上限(左右とも)。コード中で使う最大は crankHandleVal の 27、偏差×ゲインの最大は
// 画像の半幅 80 × 0.32 = 25.6(pattern 52)なので、それらを切らない 30 とする。
// このとき PWM のパルス幅は 1.07ms〜1.59ms(中心 1.33ms)で、サーボの一般的な範囲に収まる
#define HANDLE_MAX_ANGLE 30

// 走行終了(pattern 101)にする走行距離(エンコーダのカウント)。走行開始時に 0 から数える。
// 完走ログ(data0007)の合計は約 33,800(エンコーダ値は端数切り捨てのため実際は 35,000 前後)で、
// 最後のクランクの約 800 カウント後が終点。その手前の 34,000 とする
// ※推定値。ログの course 列(実測)を見て調整する
#define COURSE_END_COUNT 34000

// ライン検出の明るさ閾値の下限(pattern 5 以降)。暗い画像での誤検知を防ぐ
// 根拠: ログ data0011 で、最大輝度が 200 未満なのにフラグが立った47行のうち44行は、左クランク後の
// 暗い区間(35.6〜39秒、最大輝度 39〜171)で、そこでハーフラインを誤検知して 53 がタイムアウトした。
// 本物のハーフラインはすべて最大輝度 255(閾値 239)だった
#define LINE_BRIGHTNESS_MIN 100 // 200 から。暗い場所の本物のハーフラインが全部 0 になったため(ログ data0053/0054)
// 画像が暗めと見なす最大輝度。これ未満では、片側ハーフラインは、はっきりした横線のときだけ受け付ける
#define LINE_DIM_MAX 213

// ハーフライン・クロスライン検出を受け付ける偏差 |allDeviation[23]| の上限(pattern 11)
#define HALFLINE_MAX_DEV 50

// 片側ハーフラインを受け付けない lineBlankMs の下限(ms)と上限(ms)。本物は 0 だった
#define LINE_BLANK_MAX_MS 100
#define LINE_BLANK_CAP_MS 600

// 偏差が大きく外れた直後の、片側ハーフライン(レーンチェンジ)の検出を無視する条件。
// |allDeviation[23]| が LINE_DEV_BIG 以上になってから LINE_DEV_BIG_HOLD_MS の間は受け付けない
#define LINE_DEV_BIG 45
#define LINE_DEV_BIG_HOLD_MS 800

// クロスライン後(pattern 22, 23)に、車がほぼ止まっていたら出力を上げて、動かす。
// エンコーダ値が 1 以下の状態が CRANK_STALL_MS 続いたら、出力を CRANK_STALL_POWER にする
#define CRANK_STALL_MS 200

// 低速のときの出力の引き上げ(pattern 11)。エンコーダ値が LOWSPEED_ENC を下回ったぶん × LOWSPEED_GAIN
#define LOWSPEED_ENC 10
#define LOWSPEED_GAIN 3
#define LOWSPEED_MAX_POWER 84 // 動き出しが急で蛇行する(満充電、ログ data0044)ため、上限を 100 から 94、さらに基本出力 74 の +10 に
#define CRANK_STALL_POWER 85

// クランク手前(pattern 22, 23)の速度をそろえる。エンコーダ値が CRANK_HOLD_TARGET を超えたぶん ×
// CRANK_HOLD_GAIN だけ出力を下げる(最小 CRANK_HOLD_MIN)
#define CRANK_HOLD_TARGET 15
#define CRANK_HOLD_GAIN 4
#define CRANK_HOLD_MIN -20

// レーンチェンジ中の速度維持(pattern 52, 53)。上りなどで速度が落ちて止まると、旋回しても
// 曲がれない(ログ data0006: 52 でエンコーダ 23 -> 0、旋回(55)の間も 0 のまま)。
// エンコーダ値が LANE_HOLD_TARGET を下回った分だけ出力を足す。速いときは基本出力のまま
#define LANE_HOLD_TARGET 14
#define LANE_HOLD_GAIN 3
#define LANE_HOLD_MAX 85
#define LANE_TURN_MAX 100 // 右レーンチェンジの旋回(pattern 55)で左モータを引き上げる上限

// 下り坂の減速(pattern 11)。エンコーダ値が DOWNHILL_ENC を超えると、超えたぶん × DOWNHILL_GAIN %
// だけ出力を下げる(最小 DOWNHILL_MIN_POWER %)
// ↓ 速度の上限としても使う。満充電・モータが冷えているときは同じ指令でも速く走り(14:40 の走行は
//   エンコーダ 26 以上が 60%、32 以上が 36%。それまでは 26% と 5.8%)、速度 26〜31 で |d23|>40 が
//   32%(以前 12.7%)とカーブがふらついたため、33 / 2 / 70 から 28 / 3 / 64 にした
// 満充電で暴走気味のため、さらに 28 / 3 / 64 から 25 / 4 / 60 にした
#define DOWNHILL_ENC 28 // 33 から。下り坂でエンコーダ 30 以上になり、カーブの偏差が大きく振れ(標準偏差 10 -> 17)、クランク入口が速いと右クランクの出口で +57 まで曲がりすぎた(ログ data0067/0068)
#define DOWNHILL_GAIN 3
#define DOWNHILL_MIN_POWER 64

// はっきりした横線と見なす縦方向の山(片側の窓の最大画素数)
#define LINE_BAR_CLEAR_PEAK 23 // 25 から。偏差が大きかった直後でも、孤立した山(形の条件つき)なら右レーンチェンジを受け付ける(ログ data0067@行 916: 山 24 で見逃した)

// 左右の全幅の横線が、この時間(ms)以内に両方出たら、クロスラインと見なす
// (ログ: クロス -> クランクの正しい遷移では当てはまり、本物のレーンチェンジ11件では当てはまらない)
#define CROSS_EVIDENCE_MS 170
// クロスラインの見逃しの判定に使う、全幅の横線の山(片側の窓の画素数の最大。窓は 27 画素)
#define CROSS_FULL_PEAK 27
#define CRANK_FAST_ENC 16     // 右クランクの入口がこれより速いと、旋回を短くする
#define CRANK_FAST_GAIN 5     // 超えたぶん × この値(ms)だけ短くする
#define CRANK_RIGHT_MIN_MS 320
#define DRIVE_STALL_START_MS 350 // 止まってから後退するまで(失速の p90 は 18 フレーム = 300ms)
#define DRIVE_STALL_BACK_MS 80   // 後退する時間
#define DRIVE_STALL_BACK_POWER -60
#define DRIVE_STALL_MIN_COURSE 300 // スタート直後(止まった状態からの発進)は対象外
#define SHARP_PEAK 23 // 孤立した横線の山の下限(基準の 26 より少し低い)
#define SHARP_DIFF 8  // 両隣の行との差の下限
#define SHARP_MAX_DEV 15 // 孤立した山を使う |d23| の上限(本物の検出時は 1〜5)
#define BAR_ROWS_MAX 2 // 全幅の行がこれより多いフレームは、横線の証拠にしない(画面全体が白いちらつき)

// カーブの減速(pattern 11)。|allDeviation[23]| が CURVE_SLOW_DEV を超えると、超えたぶん ×
// CURVE_SLOW_RATE_PERCENT % だけ出力を下げる(最小 CURVE_SLOW_MIN_POWER)。偏差 60 で約 9% 下がる
#define CURVE_SLOW_DEV 25          // 30 から。偏差が大きくなる前から減速する
#define CURVE_SLOW_RATE_PERCENT 40 // 30 から
#define CURVE_SLOW_MIN_POWER 60    // 66 から。基本出力を 74 に下げたため、カーブで減速できるように
// 速度が CURVE_SLOW_ENC を超えているときは、超えたぶん × CURVE_SLOW_ENC_GAIN % をさらに下げる
// (ログ data0019: 速度が上がるほどカーブの偏差の振れが大きい。山-谷の平均 15 -> 27 -> 36 -> 53)
#define CURVE_SLOW_ENC 24
#define CURVE_SLOW_ENC_GAIN 2

//------------------------------------------------------------------//
// マスク値設定 ×：マスクあり(無効)　○：マスク無し(有効)
//------------------------------------------------------------------//
#define MASK2_2 0x66 // ×○○××○○×
#define MASK2_0 0x60 // ×○○×××××
#define MASK0_2 0x06 // ×××××○○×
#define MASK3_3 0xe7 // ○○○××○○○
#define MASK0_3 0x07 // ×××××○○○
#define MASK3_0 0xe0 // ○○○×××××
#define MASK4_0 0xf0 // ○○○○××××
#define MASK0_4 0x0f // ××××○○○○
#define MASK4_4 0xff // ○○○○○○○○

//------------------------------------------------------------------//
// Define(NTSC-Video)
//------------------------------------------------------------------//
#define VIDEO_INPUT_CH (DisplayBase::VIDEO_INPUT_CHANNEL_0)
#define VIDEO_INT_TYPE (DisplayBase::INT_TYPE_S0_VFIELD)
#define DATA_SIZE_PER_PIC (2u)

//! Frame buffer stride: Frame buffer stride should be set to a multiple of 32 or 128
//  in accordance with the frame buffer burst transfer mode.
#define PIXEL_HW (160u) // QVGA
#define PIXEL_VW (120u) // QVGA
#define VIDEO_BUFFER_STRIDE (((PIXEL_HW * DATA_SIZE_PER_PIC) + 31u) & ~31u)
#define VIDEO_BUFFER_HEIGHT (PIXEL_VW)

//------------------------------------------------------------------//
// ここから自作defineを追加
//------------------------------------------------------------------//

#define LOG_NUM (4000u) // ログ保存数

#define IMAGE_WIDTH 160                    // 画像のX列数
#define IMAGE_HEIGHT 120                   // 画像のY行数
#define IMAGE_CENTER IMAGE_WIDTH / 2       // 画像の中心
#define IMAGE_RIGHT_EDGE IMAGE_WIDTH - 1   // 画像の右端
#define IMAGE_BOTTOM_EDGE IMAGE_HEIGHT - 1 // 画像の下端

#define MAX_MOTOR_POWER 100

//------------------------------------------------------------------//
// Constructor
//------------------------------------------------------------------//
// Create DisplayBase object
DisplayBase Display;

Ticker interrput;
UnbufferedSerial pc(USBTX, USBRX);

DigitalOut LED_R(P6_13);     // LED1 on the GR-PEACH board
DigitalOut LED_G(P6_14);     // LED2 on the GR-PEACH board
DigitalOut LED_B(P6_15);     // LED3 on the GR-PEACH board
DigitalOut USER_LED(P6_12);  // USER_LED on the GR-PEACH board
DigitalIn user_botton(P6_0); // SW1 on the GR-PEACH board

BusIn dipsw(P7_15, P8_1, P2_9, P2_10); // SW1 on Shield board

DigitalOut Left_motor_signal(P4_6);  // Used by motor function
DigitalOut Right_motor_signal(P4_7); // Used by motor function
DigitalIn push_sw(P2_13);            // SW1 on the Motor Drive board
DigitalOut LED_3(P2_14);             // LED3 on the Motor Drive board
DigitalOut LED_2(P2_15);             // LED2 on the Motor Drive board

Encoder encoder;

//------------------------------------------------------------------//
// Prototype
//------------------------------------------------------------------//
void init_Camera(void);
void ChangeFrameBuffer(void);
static void IntCallbackFunc_Vfield(DisplayBase::int_type_t int_type);
static void WaitVfield(const int32_t wait_count);
static void IntCallbackFunc_Vsync(DisplayBase::int_type_t int_type);
static void WaitVsync(const int32_t wait_count);
void init_MTU2_PWM_Motor(void); // Initialize PWM functions
void init_MTU2_PWM_Servo(void); // Initialize PWM functions
void intTimer(void);            // 1ms period
unsigned char user_button_get(void);
void led_m(int time, int r, int g, int b);
void led_m_process(void); // Only function for interrupt

unsigned char sensor_inp(unsigned char mask);
int check_crossline(void);
int check_rightline(void);
int check_leftline(void);
void led_out(int led);
unsigned char pushsw_get(void);
void motor(int accele_l, int accele_r);
void handle(int angle);
int laneHoldPower(int basePower);
int laneTurnPower(int basePower);
int crankDrivePower(int basePower);
int lineBarPeak(bool leftSide);
bool lineSingleOK(bool leftSide);
int lineBarRows(bool leftSide);
bool lineBarSharp(bool leftSide);
bool lineHalf(bool leftSide);
bool lineCrossSeen(void);
int lineBarPeakRow(bool leftSide);
unsigned char dipsw_get(void);
unsigned char shikiichi_henkan(int gyou, int s, int sa);
char getImage(int ix, int iy);

int getCompileYear(const char *p);
int getCompileMonth(const char *p);
int getCompileDay(const char *p);
int getCompileHour(const char *p);
int getCompilerMinute(const char *p);
int getCompilerSecond(const char *p);
unsigned long convertBCD_CharToLong(unsigned char hex);

//------------------------------------------------------------------//
// ここから自作関数のプロトタイプ宣言を追加
//------------------------------------------------------------------//
void easyCreateDeviation(int rowNum);
void createLineFlag(int rowNum); // ラインを検出する行数); // ラインフラグを生成する関数　　    switch (counter++)内で画像更新につき一回ごと実行
void createDeviation(void);
void edgeTracerArrey(void);

void createHandleVal(void);
void createMotorVal(void);
void createBrakeMotorVal(int targetSpeed);

void komatsuHensa(void);

//------------------------------------------------------------------//
// Global variable (NTSC-video)
//------------------------------------------------------------------//
static uint8_t FrameBuffer_Video_A[VIDEO_BUFFER_STRIDE * VIDEO_BUFFER_HEIGHT] __attribute((section("NC_BSS"), aligned(16))); // 16 bytes aligned!;
static uint8_t FrameBuffer_Video_B[VIDEO_BUFFER_STRIDE * VIDEO_BUFFER_HEIGHT] __attribute((section("NC_BSS"), aligned(16))); // 16 bytes aligned!;
uint8_t *write_buff_addr = FrameBuffer_Video_A;
uint8_t *save_buff_addr = FrameBuffer_Video_B;
static volatile int32_t vsync_count;
static volatile int32_t vfield_count;
static volatile int32_t vfield_count2 = 1;
static volatile int32_t vfield_count2_buff;

//------------------------------------------------------------------//
// Global variable for Image process
//------------------------------------------------------------------//
unsigned char ImageData_A[((PIXEL_HW * 2) * PIXEL_VW)];
unsigned char ImageData_B[(PIXEL_HW * PIXEL_VW)];
unsigned char ImageComp_B[(PIXEL_HW * PIXEL_VW)];
unsigned char ImageBinary[(PIXEL_HW * PIXEL_VW)];

//------------------------------------------------------------------//
// Global variable for Trace program
//------------------------------------------------------------------//
const char *C_DATE = __DATE__; // コンパイルした日付
const char *C_TIME = __TIME__; // コンパイルした時間
const char monthStr[] = {"JanFebMarAprMayJunJulAugSepOctNovDec"};
// 月変換テーブル

volatile unsigned long cnt1; // Used within main
volatile unsigned long cnt_printf;
volatile unsigned long cnt_msd;
volatile unsigned long cnt_msdwritetime;
volatile unsigned long cnt_debug;

volatile int pattern;      // Pattern numbers
volatile int initFlag = 1; // Initialize flag

volatile int mled_time, mled_r, mled_g, mled_b;
volatile int debug_mode;

FILE *fp;
struct tm t; // microSDの日付用
volatile unsigned char sensor_bin;
volatile unsigned char bar;
volatile int log_pattern = 901;
volatile int log_mode; // 0:待機 1:ファイルオープン
                       // 2:ログ記録中 3:ログファイルクローズ
                       // ※クローズしないとファイルが保存されない
volatile int msdError;
volatile int msd_handle, msd_l, msd_r;

//------------------------------------------------------------------//
// ここから自作のグローバル変数を追加
//------------------------------------------------------------------//
volatile int motorSpeed;  // モーター出力指示の変数
volatile int motorTarget; // エンコーダーのモーター目標速度
volatile int motorAcsel;  // モーターのアクセルパワー
volatile int motorBreake; // モーターのブレーキパワー
volatile int motorNul;    // モーターのニュートラルパワー

volatile signed int deviationDifference;

volatile int easyImageData[IMAGE_WIDTH];
volatile int easyDifference[IMAGE_WIDTH];
volatile int easyDeviation;
volatile int easyDifferencePoint[IMAGE_WIDTH];

volatile bool endflag = false;

volatile bool lineflag_center = false;
volatile bool lineflag_left = false;
volatile bool lineflag_right = false;
volatile bool lineflag_cross = false;

volatile signed int allDeviation[IMAGE_HEIGHT];

volatile signed int leftDeviation[IMAGE_WIDTH];
volatile signed int rightDeviation[IMAGE_WIDTH];
volatile signed int difference[IMAGE_HEIGHT][IMAGE_WIDTH];

volatile signed int encoderAcceleration;
volatile signed int lastEncoderSpeed;

volatile int handleVal;

volatile int leftMotor;
volatile int rightMotor;

volatile int leftBrakeMotor;
volatile int rightBrakeMotor;

volatile int crankMotorPowerIN;
volatile int crankMotorPowerOUT;
volatile int crankHandleVal;

volatile int laneMotorPowerLeft;
volatile int laneMotorPowerRight;
volatile int laneHandleVal;

volatile int laneCounterMotorPowerLeft;
volatile int laneCounterMotorPowerRight;
volatile int laneCounterHandleVal;

volatile int laneStraightMotorPower;

volatile int lineSkipDistance;

volatile int crankDistance;
volatile int laneDistance;
volatile int laneAfterDistance;
volatile int laneCounterDistance;
volatile bool resetFlag = true;

volatile int minIndex;

// ログ用: createLineFlag の検出内容(ハーフライン・クロスラインの閾値調整のデータ収集)
#define LINE_DBG_IMAGE_N 54  // 左右ライン検出に使う画素数(中心 ±27。crosslineWidth 55 / 2)
#define LINE_DBG_CENTER_N 40 // 中心線検出に使う画素数(centerWidth 40)
volatile int lineDbgRow;      // 検出に使った行(先頭行。4行分の最大値を使う)
volatile int lineDbgMax;      // 4行分の最大輝度
volatile int lineDbgThr;      // 明るさの閾値(最大輝度 × 倍率)
volatile int lineDbgLeft;     // 左側で閾値を超えた画素数
volatile int lineDbgRight;    // 右側で閾値を超えた画素数
volatile int lineDbgCenter;   // 中心線で閾値を超えた画素数
volatile int lineDbgCrossThr; // 左右の判定基準(この半分を超えると検出)
// 縦方向の広がり(横線と、カーブの白い線を区別するための調査用)。各行で、左右の窓の中で
// 閾値を超えた画素数を数える。横線なら1〜2行に集中し、斜めの線なら多くの行に出るはず
#define LINE_DBG_ROWS 6
volatile unsigned char lineDbgRowLeft[LINE_DBG_ROWS];
volatile unsigned char lineDbgRowRight[LINE_DBG_ROWS];
// ライン(中心線を含む白)を見失っていた時間の目安。見失い中の片側ハーフライン検出を無視するのに使う
volatile int lineBlankMs;
volatile int lineDevBigMs; // 直前に偏差が大きく外れていた時間の目安(0 なら外れていない)
volatile int crankStallMs; // pattern 22, 23 で、車がほぼ止まっている時間(ms)
volatile int driveStallMs; // pattern 11 で、車がほぼ止まっている時間(ms)。後退して引っかかりを外すために使う
volatile int leftBarMs;    // 左側で全幅の横線が出てからの時間の目安(ms)
volatile int rightBarMs;   // 同、右側
volatile int leftBarRow;   // その横線が出た行の番号(LINE_DBG_ROWS の添え字)
volatile int rightBarRow;  // 同、右側
// crossReason: 1 = 11 で検出の行に左右同時(21 へ), 2 = 52 で片側の線(lineflag)が見えた(反対側 / 同じ側の続き),
//              3 = 52 で別フレームの横線の証拠だけ(lineflag は立っていない), 4 = 52 で検出の行に左右同時
// laneEvent: 1 = 左ハーフ(51), 2 = 右ハーフ(51), 11 = 52->53, 12 = 52 の時間切れ->11, 13 = 52->22,
//            21 = 53->54(中心線が切れた), 22 = 53 の時間切れ->11
volatile int crossReason;
volatile int laneEvent;
volatile int laneEventAge;
volatile unsigned char lineDbgRowCenter[6];
volatile int crankRightMs = 390; // 右クランク(41)の継続時間(入口の速度で変える)
volatile int crankScoreLeft;  // pattern 23 の間に見えた左側の線の最大画素数(クランクの向きの判定用)
volatile int crankScoreRight; // 同、右側
volatile unsigned char lineDbgImage[LINE_DBG_IMAGE_N];
volatile unsigned char lineDbgCenterData[LINE_DBG_CENTER_N];

typedef struct
{
    unsigned int cnt_msdwritetime;
    unsigned int pattern;
    unsigned int convertBCD;
    signed int handle;
    signed int hennsa;
    unsigned int encoder;
    signed int motorL;
    signed int motorR;
    signed int flagL;
    signed int flagK;
    signed int flagR;
    signed int flagS;
    signed int total;
    signed int dev20; // 操舵に使う行の偏差(pattern 22,23 は 20 行目)
    signed int dev23; // (pattern 11 は 23 行目)
    signed int dev28; // (pattern 52,53 は 28 行目)
    signed int course; // 走行開始からの走行距離(COURSE_END_COUNT の調整用)
    signed int accel;  // エンコーダの変化量(同じ出力での坂の目安)
    signed int lineRow;
    signed int lineMax;
    signed int lineThr;
    signed int lineLeft;
    signed int lineRight;
    signed int lineCenter;
    signed int lineCrossThr;
    unsigned char rowLeft[LINE_DBG_ROWS];  // 縦方向の広がり(左)
    unsigned char rowRight[LINE_DBG_ROWS]; // 同(右)
    signed int devFar8;  // 遠い行の偏差(カーブの先読みの設計用)
    signed int devFar14;
    signed int devFar40;
    // レーンチェンジ・クロスの判断の調査用(末尾に追加。ログ data0055 で左ハーフラインが 22 へ誤分岐した調査から)
    signed int crossReason;   // 直近でクロス(22)へ進んだ理由(下の定義を参照)
    signed int laneEvent;     // 直近のレーンチェンジの出来事(下の定義を参照)
    signed int laneEventAge;  // その出来事からの経過(ms)
    signed int barMsLeft;     // 左の全幅の横線の記録(leftBarMs)
    signed int barMsRight;
    signed int barRowLeft;
    signed int barRowRight;
    signed int barRowsLeft;   // 全幅(27)の行の数。3 以上は画面全体が白い(ちらつき)として証拠から除く
    signed int barRowsRight;
    signed int blankMs;       // lineBlankMs
    signed int devBigMs;      // lineDevBigMs
    signed int patternMs;     // cnt1(今の pattern に入ってからの ms)
    signed int scoreLeft;     // crankScoreLeft
    signed int scoreRight;
    signed int rawCnt;        // エンコーダの 1 フレームぶんの生のカウント(平均する前)
    signed int driveStall;    // driveStallMs
    unsigned char rowCenter[LINE_DBG_ROWS]; // 中心線の窓で閾値を超えた画素数(行 8,16,24,32,40,48)
    unsigned char lineImage[LINE_DBG_IMAGE_N];
    unsigned char lineCenterData[LINE_DBG_CENTER_N];

    // int senn(int linegyou)関数内で直接取得
    // ログ取得用(生データ)
    signed int imageData0[160]; // 白線検出時に使用する生データ
    // signed int imageData1[160]; // 白線検出時に使用する生データ

    // signed int imageData2[160]; // 白線検出時に使用する生データ

} SDLOG_T;

SDLOG_T log_data[LOG_NUM]; // ログ保存データ
unsigned int log_no = 0;   // ログの記録番地（時間）

///****************************************************************
// Main function
///****************************************************************
int main(void)
{
    int x, y, i;
    char moji_work[128], c;
    int sw_now = 0, sw_before = -1;

    initFlag = 1; // Initialization start

    // 起動時にボタンが押されているとデバッグモードON
    if (user_button_get() != 0)
    {
        debug_mode = 1;
    }

    // Camera start
    init_Camera();
    // wait to stabilize NTSC signal (about 170ms)
    ThisThread::sleep_for(200ms);

    // Initialize MCU functions
    init_MTU2_PWM_Motor();
    init_MTU2_PWM_Servo();
    encoder.init();
    interrput.attach(&intTimer, 1ms);
    pc.baud(230400);
    printf("\033[H"); // デバッグ用画面クリア
    printf("\033[2J");

    // Initialize Micon Car state
    handle(0);
    motor(0, 0);
    led_out(0x0);
    led_m(10, 0, 1, 1); // 10% R=0,G=1,B=1

    t.tm_sec = getCompilerSecond(C_TIME);      // 0-59
    t.tm_min = getCompilerMinute(C_TIME);      // 0-59
    t.tm_hour = getCompileHour(C_TIME);        // 0-23
    t.tm_mday = getCompileDay(C_DATE);         // 1-31
    t.tm_mon = getCompileMonth(C_DATE) - 1;    // 0-11 +1する
    t.tm_year = getCompileYear(C_DATE) - 1900; // -1900する
    time_t seconds = mktime(&t);
    set_time(seconds);

    SdUsbConnect storage("storage");
    // storage.wait_connect(); // 認識するまでここで止まってしまうのでこの命令は使えない
    cnt_msd = 0;
    while (storage.connect() == 0)
    { // STORAGE_NON = 0
        ThisThread::sleep_for(100ms);
        if (cnt_msd >= 1000)
        { // この時間以上microSDの接続が確認できなければエラー
            msdError = 1;
            break;
        }
    }
    if (msdError == 1)
    {
        led_m(50, 1, 0, 0);
        cnt_msd = 0;
        while (cnt_msd < 2000)
        { // 2s待つ
        }
    }

    initFlag = 0; // Initialization end

    // Debug Program
    if (debug_mode == 1)
    {
        led_m(10, 0, 1, 1);

        while (1)
        {
            // LEDにモニターする
            led_out((sensor_inp(0x80) >> 6) | sensor_inp(0x01));
            USER_LED = sensor_inp(0x18) != 0x00 ? 1 : 0;

            // ユーザーボタンを(長めに)押すとデバッグ画面を切り換える
            if (cnt_debug >= 10)
            {
                cnt_debug = 0;
                sw_now = user_button_get();
                if (sw_now == 1 && sw_before == 0)
                {
                    debug_mode++;
                    if (debug_mode >= 5)
                    {
                        debug_mode = 1;
                    }
                    printf("\033[H");
                    printf("\033[2J"); // 画面クリア
                }
                sw_before = sw_now;
            }

            if (cnt_printf >= 200)
            {
                cnt_printf = 0;

                switch (debug_mode)
                {
                case 1:
                    // 補正値で表示 しきい値180以上を"1" 180を変えると、しきい値が変わる
                    // printf("shikii chi 180\r\n");
                    // for (y = 0; y < 30; y++)
                    // {
                    //     printf("%3d:%08ld ", y + 0, convertBCD_CharToLong(shikiichi_henkan(y + 0, 180, 8)));
                    //     printf("%3d:%08ld ", y + 30, convertBCD_CharToLong(shikiichi_henkan(y + 30, 180, 8)));
                    //     printf("%3d:%08ld ", y + 60, convertBCD_CharToLong(shikiichi_henkan(y + 60, 180, 8)));
                    //     printf("%3d:%08ld ", y + 90, convertBCD_CharToLong(shikiichi_henkan(y + 90, 180, 8)));
                    //     printf("\r\n");
                    // }
                    printf("\x1b[44m%d\x1b[49m", minIndex);
                    break;

                case 2:
                    // https://www.sejuku.net/blog/24934
                    // 文字の色
                    // \x1b[30m 黒 \x1b[31m 赤 \x1b[32m 緑 \x1b[33m 黄
                    // \x1b[34m 青 \x1b[35m マゼンダ \x1b[36m シアン
                    // \x1b[37m 白 \x1b[39m デフォルトに戻す
                    // 背景色の指定
                    // \x1b[40m 黒 \x1b[41m 赤 \x1b[42m 緑 \x1b[43m 黄
                    // \x1b[44m 青 \x1b[45m マゼンダ \x1b[46m シアン
                    // \x1b[47m 灰 \x1b[49m デフォルトに戻す

                    // 1行飛ばしで表示(しきい値180以上を"1"とする)
                    printf("shi 0         0         0         0         0         0         0         0         0         0         1         1         1         1         1         1        1\r\n");
                    printf("kii 0         1         2         3         4         5         6         7         8         9         0         1         2         3         4         5        5\r\n");
                    printf("180 0123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789\r\n");
                    for (y = 0; y < 120; y += 2)
                    {
                        printf("%03d:", y);
                        for (x = 0; x < 160; x++)
                        {
                            c = getImage(x, y) >= 200 ? 1 : 0; // 180を変えるとしきい値が変わる
                            if (x == -allDeviation[y] + 80)
                            {
                                printf("\x1b[43m%d\x1b[49m", c);
                            }
                            else if (x == -leftDeviation[y] + 80)
                            {
                                printf("\x1b[44m%d\x1b[49m", c);
                            }
                            else if (x == -rightDeviation[y] + 80)
                            {
                                printf("\x1b[41m%d\x1b[49m", c);
                            }
                            else
                            {
                                printf("%d", c);
                            }
                        }
                        printf("  \r\n");
                    }
                    printf("\033[H");
                    break;

                case 3:
                    // https://www.sejuku.net/blog/24934
                    // 文字の色
                    // \x1b[30m 黒 \x1b[31m 赤 \x1b[32m 緑 \x1b[33m 黄
                    // \x1b[34m 青 \x1b[35m マゼンダ \x1b[36m シアン
                    // \x1b[37m 白 \x1b[39m デフォルトに戻す
                    // 背景色の指定
                    // \x1b[40m 黒 \x1b[41m 赤 \x1b[42m 緑 \x1b[43m 黄
                    // \x1b[44m 青 \x1b[45m マゼンダ \x1b[46m シアン
                    // \x1b[47m 灰 \x1b[49m デフォルトに戻す

                    // 1行飛ばしで表示(しきい値180以上を"1"とする)
                    printf("shi 0         0         0         0         0         0         0         0         0         0         1         1         1         1         1         1        1\r\n");
                    printf("kii 0         1         2         3         4         5         6         7         8         9         0         1         2         3         4         5        5\r\n");
                    printf("180 0123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789\r\n");
                    for (y = 0; y < 120; y += 2)
                    {
                        printf("%03d:", y);
                        for (x = 0; x < 160; x++)
                        {
                            c = getImage(x, y) >= 200 ? 1 : 0; // 180を変えるとしきい値が変わる
                            if (x == minIndex + 80 && y == 60)
                            {
                                printf("\x1b[43m%d\x1b[49m", c);
                            }

                            else
                            {
                                printf("%d", c);
                            }
                        }
                        printf("  \r\n");
                    }
                    printf("\033[H");
                    break;

                case 4:
                    // 60～119行を表示(しきい値120以上を"1"とする)
                    printf("shi 0         0         0         0         0         0         0         0         0         0         1         1         1         1         1         1        1\r\n");
                    printf("kii 0         1         2         3         4         5         6         7         8         9         0         1         2         3         4         5        5\r\n");
                    printf("120 0123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789012345678901234567890123456789\r\n");
                    for (y = 60; y < 120; y++)
                    {
                        printf("%03d:", y);
                        for (x = 0; x < 160; x++)
                        {
                            c = getImage(x, y) >= 120 ? 1 : 0; // 120を変えるとしきい値が変わる
                            if ((y == 110 || y == 111 || y == 112 || y == 113 || y == 114) && (x == 31 || x == 128))
                            {
                                printf("\x1b[43m%d\x1b[49m", c);
                            }
                            else
                            {
                                printf("%d", c);
                            }
                        }
                        printf("  \r\n");
                    }
                    printf("\033[H");
                    break;
                }
            }
        }
    }

    // 通常走行
    // ターミナルに出力とmicroSDへログ保存
    // 走行プログラムは、intTimer関数(1msごとの割り込み)で行う
    while (1)
    {

        // ログ保存処理
        if (endflag == true)
        {
            led_m(50, 1, 0, 0); // スタートバーセットOK状態→緑色点灯

            i = 0;
            if ((fp = fopen("/storage/renban.txt", "r")) != NULL)
            {
                fscanf(fp, "%d", &i);
                fclose(fp);
            }
            if (i < 0 || i > 9999)
            {
                i = 0;
            }
            if ((fp = fopen("/storage/renban.txt", "w")) != NULL)
            {
                fprintf(fp, "%d", i + 1);
                fclose(fp);
            }
            sprintf(moji_work, "/storage/data%04d.csv", i);
            bool saveOk = false; // SD に書き込めたか
            if ((fp = fopen(moji_work, "w")) != NULL)
            {
                saveOk = true;
                fprintf(fp, "Log %d\n", i);
            }

            // fopen に失敗(SD 未挿入など)すると fp が NULL のため、書き込みは行わない
            for (unsigned int i = 0; saveOk && i < log_no; i++)
            {
                // 末尾の「,」がないと total と画像データの先頭値がつながって CSV の列がずれる
                fprintf(fp, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,",
                        log_data[i].cnt_msdwritetime,
                        log_data[i].pattern,
                        log_data[i].convertBCD,
                        log_data[i].handle,
                        log_data[i].hennsa,
                        log_data[i].encoder,
                        log_data[i].motorL,
                        log_data[i].motorR,
                        log_data[i].flagL,
                        log_data[i].flagK,
                        log_data[i].flagR,
                        log_data[i].flagS,
                        log_data[i].total,
                        log_data[i].dev20,
                        log_data[i].dev23,
                        log_data[i].dev28,
                        log_data[i].course,
                        log_data[i].accel,
                        log_data[i].lineRow,
                        log_data[i].lineMax,
                        log_data[i].lineThr,
                        log_data[i].lineLeft,
                        log_data[i].lineRight,
                        log_data[i].lineCenter,
                        log_data[i].lineCrossThr);

                // 検出に使った画素(左右ライン→中心線の順)
                for (int t = 0; t < LINE_DBG_IMAGE_N; t++)
                {
                    fprintf(fp, "%d,", log_data[i].lineImage[t]);
                }
                for (int t = 0; t < LINE_DBG_CENTER_N; t++)
                {
                    fprintf(fp, "%d,", log_data[i].lineCenterData[t]);
                }

                // ログ取得用(生データ)
                // for (int u = 0; u < 3; u++)
                // {
                for (int t = 0; t < 160; t++)
                {
                    fprintf(fp, "%d,", log_data[i].imageData0[t]);
                }

                // 縦方向の広がり(行 8,16,24,32,40,48 の左→右の順)。列位置を変えないよう末尾に追加
                for (int t = 0; t < LINE_DBG_ROWS; t++)
                {
                    fprintf(fp, "%d,", log_data[i].rowLeft[t]);
                }
                for (int t = 0; t < LINE_DBG_ROWS; t++)
                {
                    fprintf(fp, "%d,", log_data[i].rowRight[t]);
                }
                // 遠い行(8, 14, 40 行目)の偏差。列位置を変えないよう末尾に追加
                fprintf(fp, "%d,%d,%d,", log_data[i].devFar8, log_data[i].devFar14, log_data[i].devFar40);
                // レーンチェンジ・クロスの判断の調査用(同じく末尾に追加。列 294〜308、309〜314 は中心線の縦方向)
                fprintf(fp, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,",
                        log_data[i].crossReason,
                        log_data[i].laneEvent,
                        log_data[i].laneEventAge,
                        log_data[i].barMsLeft,
                        log_data[i].barMsRight,
                        log_data[i].barRowLeft,
                        log_data[i].barRowRight,
                        log_data[i].barRowsLeft,
                        log_data[i].barRowsRight,
                        log_data[i].blankMs,
                        log_data[i].devBigMs,
                        log_data[i].patternMs,
                        log_data[i].scoreLeft,
                        log_data[i].scoreRight,
                        log_data[i].rawCnt);
                for (int t = 0; t < LINE_DBG_ROWS; t++)
                {
                    fprintf(fp, "%d,", log_data[i].rowCenter[t]);
                }
                fprintf(fp, "%d,", log_data[i].driveStall); // 列 315

                fprintf(fp, "\n");

                // }
            }
            //         // microSDに保存する内容
            //         // 文字数に制限はないが、増やしすぎると10msごとにならない
            // //        fprintf(fp, "%d,%d,b%08ld,%d,%d,%x,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
            // //                int(cnt_msdwritetime % 1000), pattern,
            // //                convertBCD_CharToLong(sensor_inp(0xff)), msd_handle, ALL_hennsa[45],
            // //                encoder.getCnt(), msd_l, msd_r);
            // //    }
            if (saveOk)
            {
                fclose(fp); // fcloseしないと保存されない
            }
            while (true)
            {
                // 保存成功→青色点灯、保存失敗→赤色点灯
                led_m(50, saveOk ? 0 : 1, 0, saveOk ? 1 : 0);
            }
        }
    }
}

///****************************************************************
// Initialize functions
///****************************************************************
//------------------------------------------------------------------//
// Initialize MTU2 PWM functions
//------------------------------------------------------------------//
// MTU2_3, MTU2_4
// Reset-Synchronized PWM mode
// TIOC4A(P4_4) :Left-motor
// TIOC4B(P4_5) :Right-motor
//------------------------------------------------------------------//
void init_MTU2_PWM_Motor(void)
{
    // Port setting for S/W I/O Control
    // alternative mode

    // MTU2_4 (P4_4)(P4_5)
    GPIOPBDC4 = 0x0000;   // Bidirection mode disabled
    GPIOPFCAE4 &= 0xffcf; // The alternative function of a pin
    GPIOPFCE4 |= 0x0030;  // The alternative function of a pin
    GPIOPFC4 &= 0xffcf;   // The alternative function of a pin
                          // 2nd altemative function/output
    GPIOP4 &= 0xffcf;     //
    GPIOPM4 &= 0xffcf;    // p4_4,P4_5:output
    GPIOPMC4 |= 0x0030;   // P4_4,P4_5:double

    // Module stop 33(MTU2) canceling
    CPGSTBCR3 &= 0xf7;

    // MTU2_3 and MTU2_4 (Motor PWM)
    MTU2TCR_3 = 0x20;            // TCNT Clear(TGRA), P0φ/1
    MTU2TOCR1 = 0x04;            //
    MTU2TOCR2 = 0x40;            // N L>H  P H>L
    MTU2TMDR_3 = 0x38;           // Buff:ON Reset-Synchronized PWM mode
    MTU2TMDR_4 = 0x30;           // Buff:ON
    MTU2TOER = 0xc6;             // TIOC3B,4A,4B enabled output
    MTU2TCNT_3 = MTU2TCNT_4 = 0; // TCNT3,TCNT4 Set 0
    MTU2TGRA_3 = MTU2TGRC_3 = MOTOR_PWM_CYCLE;
    // PWM-Cycle(1ms)
    MTU2TGRA_4 = MTU2TGRC_4 = 0; // Left-motor(P4_4)
    MTU2TGRB_4 = MTU2TGRD_4 = 0; // Right-motor(P4_5)
    MTU2TSTR |= 0x40;            // TCNT_4 Start
}

//------------------------------------------------------------------//
// Initialize MTU2 PWM functions
//------------------------------------------------------------------//
// MTU2_0
// PWM mode 1
// TIOC0A(P4_0) :Servo-motor
//------------------------------------------------------------------//
void init_MTU2_PWM_Servo(void)
{
    // Port setting for S/W I/O Control
    // alternative mode

    // MTU2_0 (P4_0)
    GPIOPBDC4 = 0x0000;   // Bidirection mode disabled
    GPIOPFCAE4 &= 0xfffe; // The alternative function of a pin
    GPIOPFCE4 &= 0xfffe;  // The alternative function of a pin
    GPIOPFC4 |= 0x0001;   // The alternative function of a pin
                          // 2nd alternative function/output
    GPIOP4 &= 0xfffe;     //
    GPIOPM4 &= 0xfffe;    // p4_0:output
    GPIOPMC4 |= 0x0001;   // P4_0:double

    // Module stop 33(MTU2) canceling
    CPGSTBCR3 &= 0xf7;

    // MTU2_0 (Motor PWM)
    MTU2TCR_0 = 0x02;            // 22 // TCNT Clear(TGRA), P0φ/16 henkou
    MTU2TIORH_0 = 0x52;          // TGRA L>H, TGRB H>L
    MTU2TMDR_0 = 0x32;           // TGRC and TGRD = Buff-mode
                                 // PWM-mode1
    MTU2TBTM_0 = 0x03;           // バッファ動作転送は TCNT クリア時 tuika
    MTU2TCNT_0 = 0;              // TCNT0 Set 0
                                 // MTU2TGRA_0 = MTU2TGRC_0 = SERVO_PWM_CYCLE;
    MTU2TGRA_0 = MTU2TGRC_0 = 2; // SV パルス立ち上がり
    // PWM-Cycle(16ms)
    // MTU2TGRB_0 = MTU2TGRD_0 = 0; // Servo-motor(P4_0)
    MTU2TGRB_0 = MTU2TGRD_0 = SERVO_CENTER; // SV パルス立ち下がり ※３

    MTU2TSTR |= 0x01; // TCNT_0 Start
}

//------------------------------------------------------------------//
// Initialize Camera function
//------------------------------------------------------------------//
void init_Camera(void)
{
    // NTSC-Video
    DisplayBase::graphics_error_t error;

    // Graphics initialization process
    error = Display.Graphics_init(NULL);
    if (error != DisplayBase::GRAPHICS_OK)
    {
        printf("Line %d, error %d\n", __LINE__, error);
        while (1)
            ;
    }

    error = Display.Graphics_Video_init(DisplayBase::INPUT_SEL_VDEC, NULL);
    if (error != DisplayBase::GRAPHICS_OK)
    {
        while (1)
            ;
    }

    // Interrupt callback function setting (Vsync signal input to scaler 0)
    error = Display.Graphics_Irq_Handler_Set(DisplayBase::INT_TYPE_S0_VI_VSYNC, 0, IntCallbackFunc_Vsync);
    if (error != DisplayBase::GRAPHICS_OK)
    {
        printf("Line %d, error %d\n", __LINE__, error);
        while (1)
            ;
    }

    // Video capture setting (progressive form fixed)
    error = Display.Video_Write_Setting(
        VIDEO_INPUT_CH,
        DisplayBase::COL_SYS_NTSC_358,
        write_buff_addr,
        VIDEO_BUFFER_STRIDE,
        DisplayBase::VIDEO_FORMAT_YCBCR422,
        DisplayBase::WR_RD_WRSWA_32_16BIT,
        PIXEL_VW,
        PIXEL_HW);
    if (error != DisplayBase::GRAPHICS_OK)
    {
        printf("Line %d, error %d\n", __LINE__, error);
        while (1)
            ;
    }

    // Interrupt callback function setting (Field end signal for recording function in scaler 0)
    error = Display.Graphics_Irq_Handler_Set(VIDEO_INT_TYPE, 0, IntCallbackFunc_Vfield);
    if (error != DisplayBase::GRAPHICS_OK)
    {
        printf("Line %d, error %d\n", __LINE__, error);
        while (1)
            ;
    }

    // Video write process start
    error = Display.Video_Start(VIDEO_INPUT_CH);
    if (error != DisplayBase::GRAPHICS_OK)
    {
        printf("Line %d, error %d\n", __LINE__, error);
        while (1)
            ;
    }

    // Video write process stop
    error = Display.Video_Stop(VIDEO_INPUT_CH);
    if (error != DisplayBase::GRAPHICS_OK)
    {
        printf("Line %d, error %d\n", __LINE__, error);
        while (1)
            ;
    }

    // Video write process start
    error = Display.Video_Start(VIDEO_INPUT_CH);
    if (error != DisplayBase::GRAPHICS_OK)
    {
        printf("Line %d, error %d\n", __LINE__, error);
        while (1)
            ;
    }

    // Wait vsync to update resister
    WaitVsync(1);

    // Wait 2 Vfield(Top or bottom field)
    WaitVfield(2);
}

//------------------------------------------------------------------//
// ChangeFrameBuffer function
//------------------------------------------------------------------//
void ChangeFrameBuffer(void)
{
    // NTSC-Video
    DisplayBase::graphics_error_t error;

    // Change write buffer
    if (write_buff_addr == FrameBuffer_Video_A)
    {
        write_buff_addr = FrameBuffer_Video_B;
        save_buff_addr = FrameBuffer_Video_A;
    }
    else
    {
        write_buff_addr = FrameBuffer_Video_A;
        save_buff_addr = FrameBuffer_Video_B;
    }
    error = Display.Video_Write_Change(
        VIDEO_INPUT_CH,
        write_buff_addr,
        VIDEO_BUFFER_STRIDE);
    if (error != DisplayBase::GRAPHICS_OK)
    {
        printf("Line %d, error %d\n", __LINE__, error);
        while (1)
            ;
    }
}

//------------------------------------------------------------------//
// @brief       Interrupt callback function
// @param[in]   int_type    : VDC5 interrupt type
// @retval      None
//------------------------------------------------------------------//
static void IntCallbackFunc_Vfield(DisplayBase::int_type_t int_type)
{
    (void)int_type;

    if (vfield_count > 0)
    {
        vfield_count--;
    }
    // top or bottom (Change)
    if (vfield_count2 == 0)
        vfield_count2 = 1;
    else
        vfield_count2 = 0;
}

//------------------------------------------------------------------//
// @brief       Wait for the specified number of times Vsync occurs
// @param[in]   wait_count          : Wait count
// @retval      None
//------------------------------------------------------------------//
static void WaitVfield(const int32_t wait_count)
{
    vfield_count = wait_count;
    while (vfield_count > 0)
    {
        // Do nothing
    }
}

//------------------------------------------------------------------//
// @brief       Interrupt callback function for Vsync interruption
// @param[in]   int_type    : VDC5 interrupt type
// @retval      None
//------------------------------------------------------------------//
static void IntCallbackFunc_Vsync(DisplayBase::int_type_t int_type)
{
    (void)int_type;

    if (vsync_count > 0)
    {
        vsync_count--;
    }
}

//------------------------------------------------------------------//
// @brief       Wait for the specified number of times Vsync occurs
// @param[in]   wait_count          : Wait count
// @retval      None
//------------------------------------------------------------------//
static void WaitVsync(const int32_t wait_count)
{
    vsync_count = wait_count;
    while (vsync_count > 0)
    {
        // Do nothing
    }
}

//------------------------------------------------------------------//
// Interrupt function( intTimer )
//------------------------------------------------------------------//
void intTimer(void)
{
    static int counter = 0; // Only variable for image process
    unsigned char b;
    int myHandleVal;
    bool crankLeft, crankRight; // pattern 23 のクランクの向き(switch 内で宣言できないためここで宣言)

    cnt1++;
    cnt_msdwritetime++;
    cnt_printf++;
    cnt_msd++;
    cnt_debug++;
    static int beforEncoder = 0;

    // field check
    if (vfield_count2 != vfield_count2_buff)
    {
        vfield_count2_buff = vfield_count2;
        counter = 0;
    }

    // Top field / bottom field
    switch (counter++)
    {
    case 0:
        ImageCopy(write_buff_addr, PIXEL_HW, PIXEL_VW, ImageData_A, vfield_count2); //  0 - 59行を変換
        break;
    case 1:
        ImageCopy(write_buff_addr, PIXEL_HW, PIXEL_VW, ImageData_A, vfield_count2); // 60 - 119行を変換
        break;
    case 2:
        Extraction_Brightness(ImageData_A, PIXEL_HW, PIXEL_VW, ImageData_B, vfield_count2);
        break;
    case 3:
        Extraction_Brightness(ImageData_A, PIXEL_HW, PIXEL_VW, ImageData_B, vfield_count2);

        sensor_bin = shikiichi_henkan(60, 180, 8); //  60行目 しきい値180 隣同士の差分が8以下なら0x00にする
        // スタートバー検出 bit7とbit0のみ見る
        bar = (shikiichi_henkan(60, 120, 8) |
               shikiichi_henkan(70, 120, 8) |
               shikiichi_henkan(80, 120, 8) |
               shikiichi_henkan(90, 120, 8) |
               shikiichi_henkan(100, 120, 8)) &
              0x3c;
        break;

    case 5:
        // 画像更新ごとの更新処理
        encoder.update();
        encoderAcceleration = encoder.getCnt() - beforEncoder;
        beforEncoder = encoder.getCnt();
        // createDeviation();
        edgeTracerArrey();
        createMotorVal();

        // if (pattern != 11)
        // {
        //     createLineFlag(encoder.getCnt() + 12); // ラインを検出する行数)
        // }
        // else
        // {
        if(pattern<=4)createLineFlag(18);
        else createLineFlag(24); // ラインを検出する行数)
                            // }
        createHandleVal();

        break;

    case 6:
        MTU2TCNT_0 = 0;
        break;

    case 10:

        // log_mode == 2(走行開始から終了まで)の間だけ記録する。
        // 約60件/秒で記録するため、上限を確認しないと log_data[] を越えて書き込む
        if (endflag == false && log_mode == 2 && log_no < LOG_NUM)
        {
            // ログ（RAM）記録
            log_data[log_no].cnt_msdwritetime = cnt_msdwritetime;
            log_data[log_no].pattern = pattern;
            log_data[log_no].convertBCD = deviationDifference;
            log_data[log_no].handle = msd_handle;
            log_data[log_no].hennsa = allDeviation[60]; // 偏差を検出するプログラムを作ったら追加
            log_data[log_no].encoder = encoder.getCnt();
            log_data[log_no].motorL = msd_l /*getImage(-allDeviation[60] + IMAGE_CENTER - 35, 60)*/;
            log_data[log_no].motorR = msd_r;

            log_data[log_no].flagL = lineflag_left;
            log_data[log_no].flagK = lineflag_cross;
            log_data[log_no].flagR = lineflag_right;
            log_data[log_no].flagS = lineflag_center; // センターライン検出フラグを作ったら追加

            log_data[log_no].total = encoder.getTotalCount();
            log_data[log_no].dev20 = allDeviation[20];
            log_data[log_no].dev23 = allDeviation[23];
            log_data[log_no].dev28 = allDeviation[28];
            log_data[log_no].course = encoder.getCourseCount();
            log_data[log_no].accel = encoderAcceleration;
            log_data[log_no].lineRow = lineDbgRow;
            log_data[log_no].lineMax = lineDbgMax;
            log_data[log_no].lineThr = lineDbgThr;
            log_data[log_no].lineLeft = lineDbgLeft;
            log_data[log_no].lineRight = lineDbgRight;
            log_data[log_no].lineCenter = lineDbgCenter;
            log_data[log_no].lineCrossThr = lineDbgCrossThr;
            for (int i = 0; i < LINE_DBG_ROWS; i++)
            {
                log_data[log_no].rowLeft[i] = lineDbgRowLeft[i];
                log_data[log_no].rowRight[i] = lineDbgRowRight[i];
            }
            log_data[log_no].devFar8 = allDeviation[8];
            log_data[log_no].devFar14 = allDeviation[14];
            log_data[log_no].devFar40 = allDeviation[40];
            log_data[log_no].crossReason = crossReason;
            log_data[log_no].laneEvent = laneEvent;
            log_data[log_no].laneEventAge = laneEventAge;
            log_data[log_no].barMsLeft = leftBarMs;
            log_data[log_no].barMsRight = rightBarMs;
            log_data[log_no].barRowLeft = leftBarRow;
            log_data[log_no].barRowRight = rightBarRow;
            log_data[log_no].barRowsLeft = lineBarRows(true);
            log_data[log_no].barRowsRight = lineBarRows(false);
            log_data[log_no].blankMs = lineBlankMs;
            log_data[log_no].devBigMs = lineDevBigMs;
            log_data[log_no].patternMs = cnt1;
            log_data[log_no].scoreLeft = crankScoreLeft;
            log_data[log_no].scoreRight = crankScoreRight;
            log_data[log_no].rawCnt = encoder.getRawCnt();
            log_data[log_no].driveStall = driveStallMs;
            for (int i = 0; i < LINE_DBG_ROWS; i++)
            {
                log_data[log_no].rowCenter[i] = lineDbgRowCenter[i];
            }
            for (int i = 0; i < LINE_DBG_IMAGE_N; i++)
            {
                log_data[log_no].lineImage[i] = lineDbgImage[i];
            }
            for (int i = 0; i < LINE_DBG_CENTER_N; i++)
            {
                log_data[log_no].lineCenterData[i] = lineDbgCenterData[i];
            }
            for (int i = 0; i < 160; i++)
            {
                log_data[log_no].imageData0[i] = getImage(i, 60);
            }

            log_no++;
        }
        break;

    default:
        break;
    }

    // LED(rgb) on the GR-peach board
    led_m_process(); // LEDの点滅処理を行う

    // ラインを見失っていた時間の目安(1ms ごと)。左右と中心の窓に白がほとんど無い間は増え、
    // 白が見えている間は減る。見失いからラインを取り戻す途中の、広がった白い線を
    // ハーフラインと誤検出しないために使う(ログ data0007: 50 行中 23 行が白なしだった)
    if (lineDbgLeft <= 1 && lineDbgRight <= 1 && lineDbgCenter <= 1)
    {
        if (lineBlankMs < LINE_BLANK_CAP_MS)
        {
            lineBlankMs++;
        }
    }
    else if (lineBlankMs > 0)
    {
        lineBlankMs--;
    }

    // 直前に偏差が大きく外れていたか(1ms ごと)。|d23| が LINE_DEV_BIG 以上になったら
    // LINE_DEV_BIG_HOLD_MS を設定し、以後は 1ms ごとに減らす。坂下で車が大きくずれ、ラインを
    // 取り戻す途中の斜めの線をハーフラインと誤検出しないために使う
    // (ログ data0017/0021: 直前1秒の |d23| 最大が 54, 62。本物のレーンチェンジは 21〜35)
    if (abs(allDeviation[23]) >= LINE_DEV_BIG)
    {
        lineDevBigMs = LINE_DEV_BIG_HOLD_MS;
    }
    else if (lineDevBigMs > 0)
    {
        lineDevBigMs--;
    }

    // 左右それぞれで、全幅(縦方向の山が CROSS_FULL_PEAK)の横線が出てからの時間と、その行の番号の記録(1ms ごと)。
    // 左右が CROSS_EVIDENCE_MS 以内に、同じ高さ(行の番号の差が 1 以内)で出たら、クロスラインと見なす
    // (lineCrossSeen)。25 以上や、高さを問わない条件だと、遠い行の別の線と組み合わさって、本物の
    // ハーフラインをクロスラインと誤認した(ログ data0051@7043)ため
    // 全幅の行が 3 行以上ある(画面全体が白い)フレームは、横線ではなく露出のちらつきなので、証拠にしない。
    // 左のハーフライン(レーンチェンジ)が、その 166ms 前のちらつきを証拠にクロス(22)へ誤分岐した
    // (ログ data0055@行 1001)
    if (lineBarPeak(true) >= CROSS_FULL_PEAK && lineBarRows(true) <= BAR_ROWS_MAX)
    {
        leftBarMs = CROSS_EVIDENCE_MS;
        leftBarRow = lineBarPeakRow(true);
    }
    else if (leftBarMs > 0)
    {
        leftBarMs--;
    }
    if (lineBarPeak(false) >= CROSS_FULL_PEAK && lineBarRows(false) <= BAR_ROWS_MAX)
    {
        rightBarMs = CROSS_EVIDENCE_MS;
        rightBarRow = lineBarPeakRow(false);
    }
    else if (rightBarMs > 0)
    {
        rightBarMs--;
    }

    // レーンチェンジの出来事からの経過(ms。ログ用)
    if (laneEventAge < 9999)
    {
        laneEventAge++;
    }

    // pattern 22, 23 で車がほぼ止まっている時間(1ms ごと)
    if ((pattern == 22 || pattern == 23) && (int)encoder.getCnt() <= 1)
    {
        if (crankStallMs < 2000)
        {
            crankStallMs++;
        }
    }
    else
    {
        crankStallMs = 0;
    }

    // pattern 11 で車が止まっている時間(1ms ごと)。スタート直後は除く
    if (pattern == 11 && (int)encoder.getCnt() <= 1 && encoder.getCourseCount() >= DRIVE_STALL_MIN_COURSE)
    {
        if (driveStallMs < 2000)
        {
            driveStallMs++;
        }
    }
    else
    {
        driveStallMs = 0;
    }

    if (debug_mode != 0 || initFlag != 0)
    {
        return; // デバッグモードなら、ここで割り込み終了
                // 走行プログラムは実行しない
    }

    // モータドライブ基板のLED2個は、スタートバーの反応チェック用 スタート時にLEDが点灯するようにセットする
    led_out(((bar & 0x80) >> 6) | (bar & 0x01));

    // GR-PEACHのUSER_LED(赤色)は、sensor_inp関数の中心2個のどれかが"1"なら、点灯する
    USER_LED = sensor_inp(0x18) != 0x00 ? 1 : 0;

    if (pattern >= 11 && pattern <= 100 && user_button_get() == 1 &&
        log_mode == 2)
    {
        pattern = 101;
        log_mode = 3; // ログ保存終了
    }

    switch (pattern)
    {

    case 0:
        // スイッチ入力待ち

        if (lineflag_cross == 1)
        {
        led_m(50, 1, 1, 0); // スタートバーセットOK状態→緑色点灯

        if (pushsw_get() == 1)
        {
            pattern = 1;
            log_mode = 1; // ログファイルオープン
            cnt1 = 0;
            encoder.clear();
            break;
        }
        }
        else
        {
            led_m(10, 1, 0, 0); // スタートバーセットNG状態→赤色点灯
            if (pushsw_get() == 1)
            {
                pattern = 11;
                log_mode = 2; // ログ記録中(スタートバーを経由せず直接走行開始)
                encoder.clearCourse();
                cnt1 = 0;
                cnt1 = 0;
                break;
            }
            led_m(50, 0, 1, 0); // スタートバーセットOK状態→緑色点灯
        }
        break;

    case 1:

        // 2秒たったらバーに向けてすすむ
        if (cnt1 >= 1500)
        {
            // motor(20, 20);
            // handle(0);

        // スタートバーに到着したら
            if(cnt1>=2000)
            {
                if (lineflag_cross == 1)
                {
                    led_m(0, 0, 0, 0);
                    cnt_msdwritetime = 0;
                    pattern = 2;
                    cnt1 = 0;
                    encoder.clear();
                    break;
                }
            }
        led_m(10, 1, 1, 0);
        }
        break;

    case 2:

        handle(0);
        motor(0, 0);
        led_m(50, 0, 1, 1);
        if (lineflag_cross == 0 && cnt1 >= 800)
        {
            pattern = 3;
        }

        break;

    case 3:
        handle(0);
        motor(80, 80);
        if (encoder.getTotalCount() >= 50)
        {
            pattern = 10;
            cnt1 = 0;
        }
        break;

    case 4:
        if (lineflag_cross == 0)
        {
            pattern = 10;
            log_mode = 2; // ログ記録中
        }
        break;

    case 10:
        // スタートバーが開いたかチェック
        if (lineflag_cross == 0)
        {
            // スタート！！
            led_m(0, 0, 0, 0);
            cnt_msdwritetime = 0;
            pattern = 11;
            log_mode = 2; // ログ記録中(pattern 4 は到達しないため、ここで走行開始とする)
            encoder.clearCourse();
            encoder.setvalue(1000);
            cnt1 = 0;
            break;
        }
        led_m(10, 1, 1, 0);
        break;

    case 11:
        // 通常トレース
        led_m(50, 1, 1, 1);

        lineSkipDistance = 320;

        crankDistance = 600;

        crankHandleVal = 27;

        crankMotorPowerOUT = 60;
        crankMotorPowerIN = 40;
        // 偏差が大きいとき(蛇行して大きくずれたとき)は、画面の端のコースの線が白く広がって
        // ハーフラインに見えるため、検出しない(ログ data0005: d23 = -74 で左ハーフラインを誤検出)。
        // 本物の検出時の |d23| は、ログの範囲で 35 以下だった
        if(cnt1>900 && abs(allDeviation[23]) < HALFLINE_MAX_DEV)//if(abs(allDeviation[18])<15&&cnt1>2000)//&&encoder.getTotalCount()>400)
        {
            // 注意: 以下の3つは if が並列で、後の判定が前の pattern を上書きする。
            // lineflag_cross は left && right のときだけ成立するため、cross のときは
            // right と left も成立し、最後の left で pattern 51(左ハーフライン)になる。
            // pattern 21 には遷移せず、51 → 52 で cross を再検出して 22 へ進む。
            // else if にすると遷移が 21 → 22 に変わるため、実車で確認するまで直していない
            if (lineflag_cross)
            {
                encoder.clear();
                pattern = 21;
                crossReason = 1;
                laneEventAge = 0;
            }
        
            // 片側だけのハーフライン(レーンチェンジ)は、ラインを見失っていた直後は受け付けない。
            // 本物のレーンチェンジのハーフラインは、直前 500ms は中心線が見えていた(6件すべて)。
            // 左右同時(クロスライン)は、中心線が無いのが正常なので、この条件の対象外
            // はっきりした横線(縦方向の山が LINE_BAR_CLEAR_PEAK 以上)は、2つのガードを素通りさせる
            // (ログ data0044/0045: ガードが本物の左・右ハーフラインを止めていた)
            if (lineHalf(false) && (lineflag_left || lineSingleOK(false)))
            {
                encoder.clear();
                pattern = 51;
                laneEvent = 2;
                laneEventAge = 0;
                laneStraightMotorPower = 80;
                // 100 から短縮。旋回後の約 100〜200ms は画面に線が写らず、さらに新しい車線のラインが画面の
                // 右端(x=154)から寄ってくる間も舵 0 で直進し、右へ進みすぎてラインを飛び越えて落ちた
                // (ログ data0014)。実車所見のとおり、曲げる時間を短くする
                laneDistance = 125; // 95 から延長(まだ曲がらないため、曲げ時間を長くする。実車所見)

                // 旋回後、新しい車線に十分寄れておらず、元の車線のラインが画面の左に残って、
                // それに捕まって左へ切り戻される(ログ data0002/0008: 旋回後に d23 が +44〜+76、舵は -15〜-20)。
                // 実車所見も「ハンドルの切りが足りない」のため、-19 から -22 に増やした
                laneHandleVal = -18; // -21 から。ハンドルを曲げすぎ(実車所見。17〜19 を試す)
                laneMotorPowerLeft = 85; // 78 では旋回中に車が止まりかけた(エンコーダ 10,4,0,0,0。ログ data0005)ため 85 に戻した
                laneMotorPowerRight = -20;
                // pattern 55 は laneMotorPowerRight ではなく laneCounterMotorPowerRight を使う(従来は未代入で 0)。
                // もう少し曲げたいため、右輪を少し逆転させる(-10)
                laneCounterMotorPowerRight = -25; // -10 から。旋回後もラインが右(x=90〜120)に残る(d23 が -20〜-40)ため、内側モータをさらに逆転(実車所見、ログ data0033/0034)
            }
            if (lineHalf(true) && (lineflag_right || lineSingleOK(true)))
            {
                encoder.clear();
                pattern = 51;
                laneEvent = 1;
                laneEventAge = 0;
                laneStraightMotorPower = 80;
                laneDistance = 140;

                laneHandleVal = 23;
                laneMotorPowerLeft = -23;
                laneMotorPowerRight = 85;
                laneCounterMotorPowerRight = 0; // 左レーンチェンジは従来どおり(右レーンで -10 にするため明示する)
            }
        }
        
        motorTarget = 65; // エンコーダー目標値
        motorAcsel = 88;  // アクセル値(68 から。遅すぎる。昼前の版が一番良かった(実車所見)ため、昼前の 88 に戻す)
        motorBreake = 52; // ブレーキ値
        motorNul = 65;    // ニュートラル値

        if (motorTarget >= encoder.getCnt()) // 加速用制御
        {
            motorSpeed = motorAcsel;
        }
        else if (motorTarget <= encoder.getCnt()) // 減速制御用
        {
            motorSpeed = motorBreake;
        }
        else // ニュートラル制御
        {
            motorSpeed = motorNul;
        }
        // 下り坂で速度が上がりすぎるのを少し抑える。エンコーダ値が DOWNHILL_ENC を超えたぶんだけ
        // 出力を下げる(ログ: 平坦な高速区間は 30〜36、下り坂は最大 41。33 超は全体の約2%)
        if (motorSpeed == motorAcsel && encoder.getCnt() > DOWNHILL_ENC)
        {
            motorSpeed = motorAcsel - ((int)encoder.getCnt() - DOWNHILL_ENC) * DOWNHILL_GAIN;
            if (motorSpeed < DOWNHILL_MIN_POWER)
            {
                motorSpeed = DOWNHILL_MIN_POWER;
            }
        }
        // カーブ(偏差が大きいとき)を少し減速する。高速(エンコーダ 27〜32)のままだと偏差が
        // -64〜+58 を約0.4秒周期で振れた(ログ data0014)ため、|d23| が CURVE_SLOW_DEV を超えたぶん
        // × CURVE_SLOW_RATE_PERCENT % だけ出力を下げる(最小 CURVE_SLOW_MIN_POWER)
        {
            int curveAbsDev = abs(allDeviation[23]);
            if (curveAbsDev > CURVE_SLOW_DEV)
            {
                int curvePower = motorSpeed - (curveAbsDev - CURVE_SLOW_DEV) * CURVE_SLOW_RATE_PERCENT / 100;
                if ((int)encoder.getCnt() > CURVE_SLOW_ENC)
                {
                    curvePower -= ((int)encoder.getCnt() - CURVE_SLOW_ENC) * CURVE_SLOW_ENC_GAIN;
                }
                if (curvePower < CURVE_SLOW_MIN_POWER)
                {
                    curvePower = CURVE_SLOW_MIN_POWER;
                }
                if (curvePower < motorSpeed)
                {
                    motorSpeed = curvePower;
                }
            }
        }
        // 低速のときは出力を引き上げる。右クランクの出口から約 420 カウント先などで、モータ指令が
        // 88% のままエンコーダが 14 -> 13 -> 11 -> ... -> 0 と滑らかに失速して止まった
        // (ログ data0033/0035/0032。急停止ではなく失速の形)。エンコーダ値が LOWSPEED_ENC を下回ったぶん ×
        // LOWSPEED_GAIN だけ上げる(最大 100%)
        if ((int)encoder.getCnt() < LOWSPEED_ENC)
        {
            motorSpeed += (LOWSPEED_ENC - (int)encoder.getCnt()) * LOWSPEED_GAIN;
            // 上限を超えたら 100 ではなく上限に抑える。出力 100 だと、ほぼ必ずエンコーダが 0 になって
            // 止まる(出力 100 が 3 フレーム続いた間の平均エンコーダ 0.3〜1.2、85〜99 では 19。
            // ログ data0041/0045/0050/0055/0058)。上限の定義と、従来のコードが食い違っていた
            // 止まってしまったあとの復帰は、出力が高いほど早かった(ログ data0001〜0061 の 400 件の失速:
            // 出力 100 の中央値 5 フレーム、80〜99 は 8 フレーム)。前回「100 だから止まる」と判断して 84 に
            // 抑えたが、因果が逆(止まったから引き上げられて 100 になる)だったため、従来の 100 に戻す
            if (motorSpeed > LOWSPEED_MAX_POWER)
            {
                motorSpeed = MAX_MOTOR_POWER;
            }
        }
        motor(motorSpeed, motorSpeed);
        // 駆動系が一定の回転角で引っかかって止まり、そのまま動かないことがある(ログ data0060/0061:
        // 失速の開始位置が走行距離の 72 カウントごとに集まる。過去の全走行も同じ)。
        // 止まって DRIVE_STALL_START_MS 経ったら、短く後退して引っかかりを外し、助走をつけ直す
        if (driveStallMs >= DRIVE_STALL_START_MS && driveStallMs < DRIVE_STALL_START_MS + DRIVE_STALL_BACK_MS)
        {
            motor(DRIVE_STALL_BACK_POWER, DRIVE_STALL_BACK_POWER);
        }
        else if (driveStallMs >= DRIVE_STALL_START_MS + DRIVE_STALL_BACK_MS)
        {
            driveStallMs = 0;
        }
        // ゲイン: 0.28 だとカーブで大きくずれ(|d23|>40 が17%)、0.35 だと蛇行が増えた(舵の符号反転が
        // 0.3回/秒 から 0.5〜1.4回/秒、ログ data0001〜0006)。中間の 0.31 にしたが、実車でまだ
        // 高いとの所見のため 0.295 にした
        myHandleVal = allDeviation[23] * 0.296; // 実車所見で 0.296 に変更(0.292 でふらついたため。ただしログでは 0.292 の符号反転が 0.68〜0.91回/秒で、0.295 の 0.25〜0.34 より多かった)
        handle(myHandleVal);

        if (encoder.getCourseCount() >= COURSE_END_COUNT)
        {
            pattern = 101;
            cnt1 = 0;
        }

        break;

    case 21:
        // クロスライン検出時の処理.
        led_m(100, 1, 0, 0);
        encoder.clear();
        motor(60, 60);
        pattern = 22;
        cnt1 = 0;
        break;

    case 22:
        // クロスラインを読み飛ばす
        // motor(0, 0);
        // break;
        motor(crankDrivePower(60), crankDrivePower(60));
        myHandleVal = allDeviation[20] * 0.2;
        handle(myHandleVal);
        if (cnt1>= 130 && !lineflag_left && !lineflag_right)
        {
            lineflag_left=0;
            lineflag_right=0;
            motor(60, 60);
            pattern = 23;
            cnt1 = 0;
            encoder.clear();
            crankScoreLeft = 0; // 23 で見えた左右の線の最大画素数をリセット
            crankScoreRight = 0;
        }
        break;

    case 23:
        // クロスライン後のトレース、クランク検出

        // 左右のフラグが同時に立ったとき(全幅の線)は、従来は常に左を優先していて、右クランクで
        // 反対(左)に曲がった(ログ data0003, 0005)。本物の片側ハーフラインの画素数が基準に
        // あと 1〜2 足りずに(右 24, 25、基準は 26)見逃され、次の全幅の線で左になっていた。
        // 全幅のときは、23 の間に見えた片側の最大画素数(crankScoreLeft / Right)が多い側を採用する
        // (同数は従来どおり左)。片側だけのときは従来どおり
        crankLeft = lineflag_left && (!lineflag_right || crankScoreLeft >= crankScoreRight);
        crankRight = lineflag_right && (!lineflag_left || crankScoreRight > crankScoreLeft);
        if (crankLeft)
        {
            // while (1) {
            //     motor(0, 0);
            // }
            // 左クランクと判断]
            cnt1 = 0;
            led_m(100, 1, 1, 0);
            // バッテリーが満充電だと左クランクで曲がりすぎる(ログ 新カード data0001: 出口の d23 が -67)ため、
            // 舵を 25 から 24 に、継続(pattern 31)を 410ms から 375ms に下げた
            handle(24);
        
            motor(-100, 100);
            pattern = 31;
            encoder.clear();
            break;
        }
        if (crankRight)
        {

            // 右クランクと判断
            cnt1 = 0;
            led_m(100, 0, 1, 1);
            // 右クランクが曲がらない走行があった(ログ data0004: 出口後もラインが右の x=131 に残り、
            // 車が止まった。ほかの4回は出口で中央に戻る)。舵を -22 から -24 に、右輪を -90 から -100 にした
            handle(-24);
            motor(100, -100);
            pattern = 41;
            // 入口が速いほど出口で曲がりすぎる(出口の偏差の最大: 入口のエンコーダ 15 以下 +8〜+21、
            // 23 で +36、29 で +57。ログ data0060〜0068)ため、速いぶん旋回を短くする
            crankRightMs = 390;
            if ((int)encoder.getCnt() > CRANK_FAST_ENC)
            {
                crankRightMs = 390 - ((int)encoder.getCnt() - CRANK_FAST_ENC) * CRANK_FAST_GAIN;
                if (crankRightMs < CRANK_RIGHT_MIN_MS)
                {
                    crankRightMs = CRANK_RIGHT_MIN_MS;
                }
            }
            encoder.clear();
            break;
        }
        else if (encoder.getTotalCount() >= 700)
        {
            pattern = 11;
        }
        // 判定しなかったフレームの、左右の線の画素数の最大を覚えておく
        if (lineDbgLeft > crankScoreLeft)
        {
            crankScoreLeft = lineDbgLeft;
        }
        if (lineDbgRight > crankScoreRight)
        {
            crankScoreRight = lineDbgRight;
        }
        // 止まっているときだけ出力を上げる(ログ data0025: 23 に入った後、モータ 45% で動けず 2.8 秒止まった)
        motor(crankDrivePower(45), crankDrivePower(45));
        myHandleVal = allDeviation[20] * 0.2;
        handle(myHandleVal);
        break;

    case 31:
        // 左クランククリア処理　安定するまで少し待つ

        led_m(100, 1, 0, 1);
        if (cnt1>= 375) // 410 から短縮(満充電での曲がりすぎ対策)
        {
            //while(1) motor(0, 0);
            encoder.clear();
            pattern = 11;
            cnt1 = 0;
            resetFlag = true;
        }
        break;
    case 41:
        // 右クランククリア処理　安定するまで少し待つ
        led_m(100, 0, 1, 1);
        // 410 から短縮。右クランクの出口は「曲げすぎ」が多い(実車所見。ログの出口でも、曲げすぎ6件に対し
        // 曲げ足りず2件)。速度をそろえた(crankDrivePower)うえで、旋回を約5%短くする
        if (cnt1>= crankRightMs)
        {
           // while(1) motor(0, 0);
            encoder.clear();
            pattern = 11;
            cnt1 = 0;
            resetFlag = true;
        }
        break;

    case 51:
        // ハーフライン検出時の処理
        led_m(100, 0, 1, 0);
        pattern = 52;

        cnt1 = 0;
        break;

    case 52:
        // ハーフラインを読み飛ばす

        motor(laneHoldPower(40), laneHoldPower(40));
        myHandleVal = allDeviation[28] * 0.32;
        handle(myHandleVal);
        if (cnt1 >= lineSkipDistance && !lineflag_left && !lineflag_right)
        {
            pattern = 53;
            laneEvent = 11;
            laneEventAge = 0;
            cnt1 = 0;
        }
        // クロスラインの判定は、検出の行で左右が同時に立つ場合(lineflag_cross)に加えて、直前に左右とも
        // 全幅の横線が別々のフレームで出た場合(lineCrossSeen)も含める。速度とカメラの傾きで、左右の端が
        // 検出の行を別々のフレームで通り、左クランクのクロスラインを片側ハーフライン(レーンチェンジ)と
        // 誤認した(ログ data0047@13650、data0017@12062)ため
        if ((laneHandleVal < 0 && lineflag_left) || (laneHandleVal > 0 && lineflag_right) || lineCrossSeen())
        {
            // 理由をログに残す(2 = 反対側の線が見えた, 3 = 別フレームの横線の証拠のみ, 4 = 検出の行で左右同時)
            crossReason = lineflag_cross ? 4 : ((lineflag_left || lineflag_right) ? 2 : 3);
            laneEvent = 13;
            laneEventAge = 0;
            // 11 から 21 経由で 22 に入るときは cnt1 = 0 にしている。52 から直接入るとき cnt1 が 52 の経過時間のまま
            // で、22 の「130ms 読み飛ばす」がすぐに終わり、クロスの途中で 23 に入った
            // (ログ data0074@行 322: 52 が 8 フレームで 23 へ。クロスの2本目をクランクの印と誤認して右クランクに入った)
            cnt1 = 0;
            encoder.clear();
            pattern = 22;
            break;
        }
        if(cnt1>1500)
        {
            laneEvent = 12;
            laneEventAge = 0;
            pattern =11;
            cnt1=0;
            break;
        }
        break;

    case 53:
        // ハーフライン後のトレース、レーンチェンジ

        // 1800ms から短縮。偽のハーフラインで 53 に入ると、中心線が見えている間ずっと待って、
        // 通常トレースに戻れなかった(ログ data0062@行 518〜621: 1.7 秒)。本物は 53 に 6〜32 フレーム(100〜530ms)
        if(cnt1>900)
        {
            laneEvent = 22;
            laneEventAge = 0;
            pattern =11;
            cnt1=0;
            break;
        }
        if (!lineflag_center)
        {
            laneEvent = 21;
            laneEventAge = 0;
            pattern = 54;
            led_m(100, 1, 1, 0);

            cnt1 = 0;
            break;
        }
        motor(laneHoldPower(60), laneHoldPower(60));
        myHandleVal = allDeviation[28] * 0.2;
        handle(myHandleVal);
        
        break;

    case 54:

        // レーンチェンジ終了のチェック
        handle(0);

        motor(laneStraightMotorPower, laneStraightMotorPower);
       //while(1) motor(0, 0);
        if (cnt1 >= 35) // 55 から短縮(左右とも曲がり始めを早める。実車所見)
        {

            pattern = 55;
            led_m(100, 1, 0, 0);
            cnt1 = 0;
        }
        break;

    case 55:

        handle(laneHandleVal);
        // 右レーンチェンジ(左モータが正)は、旋回中に速度が落ちて止まる(ログ data0017/0018:
        // エンコーダ 20 -> 14 -> 10 -> 4 -> 1)ため、落ちたぶんだけ左モータを引き上げる(最大 LANE_TURN_MAX)。
        // 左レーンチェンジ(左モータが負)は従来どおり
        motor(laneMotorPowerLeft > 0 ? laneTurnPower(laneMotorPowerLeft) : laneMotorPowerLeft, laneCounterMotorPowerRight);
        if (cnt1 > laneDistance)
        {
           // while(1) motor(0, 0);
            pattern = 11;
            led_m(100, 0, 0, 0);
            cnt1 = 0;
        }
        break;

    case 101:
        // 終了　ログ保存中など
        led_m(100, 0, 1, 1);
        if (cnt1 >= 2000)
        {
            handle(0);
        }
        else
        {
            handle(handleVal);
        }
        endflag = true;
        motor(0, 0);
        break;

    default:
        // どれでもない場合は待機状態に戻す
        pattern = 0;
        break;
    }
}

////****************************************************************
// functions ( on GR-PEACH board )
////****************************************************************
//------------------------------------------------------------------//
// user_button_get Function
//------------------------------------------------------------------//
unsigned char user_button_get(void)
{
    return (~user_botton) & 0x1; // Read ports with switches
}

//------------------------------------------------------------------//
// led_m Function
//------------------------------------------------------------------//
void led_m(int time, int r, int g, int b)
{
    mled_time = time;
    mled_r = r;
    mled_g = g;
    mled_b = b;
}

//------------------------------------------------------------------//
// led_m_process Function for only interrupt
//------------------------------------------------------------------//
void led_m_process(void)
{
    static int cnt_led_m = 0;

    if (cnt_led_m < mled_time * 5)
    {
        LED_R = mled_r;
        LED_G = mled_g;
        LED_B = mled_b;
    }
    else
    {
        LED_R = 0;
        LED_G = 0;
        LED_B = 0;
    }

    cnt_led_m++;
    if (cnt_led_m >= 500)
    {
        cnt_led_m = 0;
    }
}

///*****************************************************************
// functions ( on Motor drive board )
///*****************************************************************
//------------------------------------------------------------------//
// led_out Function
//------------------------------------------------------------------//
void led_out(int led)
{
    led = ~led;
    LED_3 = led & 0x1;
    LED_2 = (led >> 1) & 0x1;
}

//------------------------------------------------------------------//
// pushsw_get Function
//------------------------------------------------------------------//
unsigned char pushsw_get(void)
{
    return (!push_sw); // Read ports with switches
}

//------------------------------------------------------------------//
// motor speed control(PWM)
// Arguments: motor:-100 to 100
// Here, 0 is stop, 100 is forward, -100 is reverse
//------------------------------------------------------------------//
void motor(int accele_l, int accele_r)
{
    int sw_data;

    if (accele_l > MAX_MOTOR_POWER)
    {
        accele_l = MAX_MOTOR_POWER;
    }
    if (accele_l < -MAX_MOTOR_POWER)
    {
        accele_l = -MAX_MOTOR_POWER;
    }

    if (accele_r > MAX_MOTOR_POWER)
    {
        accele_r = MAX_MOTOR_POWER;
    }
    if (accele_r < -MAX_MOTOR_POWER)
    {
        accele_r = -MAX_MOTOR_POWER;
    }

    msd_l = accele_l;
    msd_r = accele_r;

    // Left Motor Control
    if (accele_l >= 0)
    {
        // forward
        Left_motor_signal = 0;
        MTU2TGRC_4 = (long)(MOTOR_PWM_CYCLE - 1) * accele_l / 100;
    }
    else
    {
        // reverse
        Left_motor_signal = 1;
        MTU2TGRC_4 = (long)(MOTOR_PWM_CYCLE - 1) * (-accele_l) / 100;
    }

    // Right Motor Control
    if (accele_r >= 0)
    {
        // forward
        Right_motor_signal = 0;
        MTU2TGRD_4 = (long)(MOTOR_PWM_CYCLE - 1) * accele_r / 100;
    }
    else
    {
        // reverse
        Right_motor_signal = 1;
        MTU2TGRD_4 = (long)(MOTOR_PWM_CYCLE - 1) * (-accele_r) / 100;
    }
}

//------------------------------------------------------------------//
// laneHoldPower Function
// レーンチェンジ中(pattern 52, 53)の出力。速度が落ちたぶんだけ basePower に足す
//------------------------------------------------------------------//
// クロスライン後(pattern 22, 23)の出力。止まっているときは引き上げ、動いているときは速度をそろえる。
// 右クランクの出口が「曲げすぎ」と「ちょうどいい」でばらつく(ログ data0017〜0042)のは、
// 入口の速度が 8〜29 と大きくばらつくことが変えられる要因のため、速いときは超えたぶん減速する
// 縦方向の山: 行 8,16,24,32,40,48 のうち、片側(左なら true)の窓で閾値を超えた画素数の最大。
// 横線(ハーフライン)は1〜2行だけ全幅(25〜27)になるが、坂下などの斜めの線や白い塊は、複数の行に広がって
// 山が 20〜22 止まりになる(ログ data0021/0022/0025)
int lineBarPeak(bool leftSide)
{
    int peak = 0;

    for (int i = 0; i < LINE_DBG_ROWS; i++)
    {
        int v = leftSide ? lineDbgRowLeft[i] : lineDbgRowRight[i];
        if (v > peak)
        {
            peak = v;
        }
    }
    return peak;
}

// 片側だけのハーフライン(レーンチェンジ)を受け付けてよいか。
// ・見失い直後・偏差が大きい直後のガードは、はっきりした横線(縦方向の山 25 以上)なら素通り
// ・画像が暗めのとき(最大輝度が LINE_DIM_MAX 未満)は、はっきりした横線のときだけ受け付ける。
//   明るさ閾値の下限を 200 から 100 に下げて、暗い場所の本物を検出できるようにした代わりの条件
//   (ログ data0053/0054: レーンチェンジのあたりは最大輝度 130〜200 と暗く、下限 200 で全部 0 になった)
// ・「はっきりした横線」は、山が 25 以上で、検出の行(24 行目以降 = 添え字 2 以降)にあり、20 以上の行が 2 行以下のもの。
//   カーブで寝た線(15/20/25/25/23/21)や、遠い行だけの山(25/15/0/0/0/0)は含めない
//   (ログ data0062@行 518: カーブの右の線をハーフラインと誤検出、@行 704: 止まった車が遠い行の山で誤検出)
// ・どの受け付けでも、形が横線であること: 18 以上の行が 2 行以下で、反対側の山が 20 未満
//   (ログ data0064@行 238 / data0065@行 458: 坂下・カーブで線が広がって 4 行・3 行が高い形を誤検出。
//   data0066@行 173: 止まった車が左右とも 20 前後の塊を誤検出)
bool lineSingleOK(bool leftSide)
{
    int highRows = 0;
    for (int i = 0; i < LINE_DBG_ROWS; i++)
    {
        int v = leftSide ? lineDbgRowLeft[i] : lineDbgRowRight[i];
        if (v >= 18)
        {
            highRows++;
        }
    }
    // 止まって 150ms 以上たっているときは受け付けない(止まった車が同じ線を繰り返し検出して、
    // 止まったまま 52 → 55 を繰り返した。ログ data0061 の最後)
    if (highRows > 2 || lineBarPeak(!leftSide) >= 20 || driveStallMs >= 150)
    {
        return false;
    }
    // 山の行が、両隣の行より SHARP_DIFF 以上高い(孤立している)こと
    int pr = lineBarPeakRow(leftSide);
    int pv = leftSide ? lineDbgRowLeft[pr] : lineDbgRowRight[pr];
    bool isolated = true;
    if (pr > 0)
    {
        isolated = isolated && (pv - (leftSide ? lineDbgRowLeft[pr - 1] : lineDbgRowRight[pr - 1]) >= SHARP_DIFF);
    }
    if (pr < LINE_DBG_ROWS - 1)
    {
        isolated = isolated && (pv - (leftSide ? lineDbgRowLeft[pr + 1] : lineDbgRowRight[pr + 1]) >= SHARP_DIFF);
    }
    bool bar = (lineBarPeak(leftSide) >= LINE_BAR_CLEAR_PEAK) && pr >= 2 && isolated;
    bool guardsOk = (lineBlankMs < LINE_BLANK_MAX_MS && lineDevBigMs == 0);
    bool dimOk = (lineDbgMax >= LINE_DIM_MAX) || bar;

    return (guardsOk || bar) && dimOk;
}

// 片側の窓で、1 行だけ突き出た横線(孤立した山)があるか。検出の行(24〜27)の合算が基準の 26 に届かなくても、
// 縦方向の 6 行のどれかが SHARP_PEAK 以上で、両隣の行より SHARP_DIFF 以上多ければ横線と見なす
// (ログ data0058@行 365〜368: 左のハーフラインが 25, 24, 24 止まりで見逃された。隣の行は 10〜14)。
// カーブの線は隣の行と 1〜6 しか違わない。ちらつき(全幅の行が多い)と暗いフレームは除く
bool lineBarSharp(bool leftSide)
{
    if (lineDbgMax < LINE_DIM_MAX || lineBarRows(leftSide) > BAR_ROWS_MAX)
    {
        return false;
    }
    // 一番手前の行(添え字 5)は除く。斜めの線・カーブの線は、手前の行ほど画素が増えて、そこだけ山に見える
    // (ログ data0066@行 63, data0061@行 686, 1039: 0/9/12/14/15/23 のように手前に向かって増える形)
    for (int i = 0; i < LINE_DBG_ROWS - 1; i++)
    {
        int v = leftSide ? lineDbgRowLeft[i] : lineDbgRowRight[i];
        if (v < SHARP_PEAK)
        {
            continue;
        }
        bool sharp = true;
        if (i > 0)
        {
            int u = leftSide ? lineDbgRowLeft[i - 1] : lineDbgRowRight[i - 1];
            sharp = sharp && (v - u >= SHARP_DIFF);
        }
        if (i < LINE_DBG_ROWS - 1)
        {
            int u = leftSide ? lineDbgRowLeft[i + 1] : lineDbgRowRight[i + 1];
            sharp = sharp && (v - u >= SHARP_DIFF);
        }
        if (sharp)
        {
            return true;
        }
    }
    return false;
}

// 片側のハーフラインが見えているか。検出の行の判定(lineflag)に加えて、孤立した横線の山(lineBarSharp)も含める。
// 反対側にも山がある(クロスライン)ときは、孤立した山は使わない
bool lineHalf(bool leftSide)
{
    if (leftSide ? lineflag_left : lineflag_right)
    {
        return true;
    }
    // 偏差が大きいとき(カーブ)は、線が横に寝て孤立した山のように見えるため使わない
    // (ログ data0041〜0058 の |d23| が 20 以上のフレームの多くが該当した)
    return abs(allDeviation[23]) <= SHARP_MAX_DEV && lineBarSharp(leftSide) && !lineBarSharp(!leftSide) && lineBarPeak(!leftSide) < 20;
}

// 全幅(CROSS_FULL_PEAK)になっている行の数。本物の横線は 1〜2 行だが、画面全体が白く飛んだフレーム
// (ログ data0055@行 988, 991: 6 行中 4 行が左右とも 27)は 3 行以上になる
int lineBarRows(bool leftSide)
{
    int rows = 0;

    for (int i = 0; i < LINE_DBG_ROWS; i++)
    {
        int v = leftSide ? lineDbgRowLeft[i] : lineDbgRowRight[i];
        if (v >= CROSS_FULL_PEAK)
        {
            rows++;
        }
    }
    return rows;
}

// 縦方向の山が最大になった行の番号(LINE_DBG_ROWS の添え字)
int lineBarPeakRow(bool leftSide)
{
    int peak = -1;
    int row = 0;

    for (int i = 0; i < LINE_DBG_ROWS; i++)
    {
        int v = leftSide ? lineDbgRowLeft[i] : lineDbgRowRight[i];
        if (v > peak)
        {
            peak = v;
            row = i;
        }
    }
    return row;
}

// クロスラインを見たか: 検出の行で左右が同時に立った(lineflag_cross)、または、直前に左右とも
// 全幅の横線が出た(別々のフレームでもよい)
bool lineCrossSeen(void)
{
    return lineflag_cross || (leftBarMs > 0 && rightBarMs > 0 && abs(leftBarRow - rightBarRow) <= 1);
}

int crankDrivePower(int basePower)
{
    if (crankStallMs >= CRANK_STALL_MS)
    {
        return CRANK_STALL_POWER;
    }

    // クロスラインの手前で減速しない(実車所見)。速度は通常トレース側で落とす。
    // 従来は速いと basePower から減らしていて、エンコーダ 26 で出力 16 → 0 まで落ちた(ログ data0058)
    return basePower;
}

int laneTurnPower(int basePower)
{
    int power = basePower + (LANE_HOLD_TARGET - (int)encoder.getCnt()) * LANE_HOLD_GAIN;

    if (power < basePower)
    {
        power = basePower;
    }
    if (power > LANE_TURN_MAX)
    {
        power = LANE_TURN_MAX;
    }
    return power;
}

int laneHoldPower(int basePower)
{
    int power = basePower + (LANE_HOLD_TARGET - (int)encoder.getCnt()) * LANE_HOLD_GAIN;

    if (power < basePower)
    {
        power = basePower;
    }
    if (power > LANE_HOLD_MAX)
    {
        power = LANE_HOLD_MAX;
    }
    return power;
}

//------------------------------------------------------------------//
// handle Function
//------------------------------------------------------------------//
void handle(int angle)
{
    // 範囲外の値で angle * HANDLE_STEP が 16bit レジスタ(MTU2TGRD_0)からあふれたり、
    // サーボが機械的な限界を越えたりするのを防ぐ
    if (angle > HANDLE_MAX_ANGLE)
    {
        angle = HANDLE_MAX_ANGLE;
    }
    if (angle < -HANDLE_MAX_ANGLE)
    {
        angle = -HANDLE_MAX_ANGLE;
    }

    msd_handle = -angle;
    // When the servo move from left to right in reverse, replace "-" with "+"
    MTU2TGRD_0 = SERVO_CENTER - angle * HANDLE_STEP;
}

///*****************************************************************
// functions ( on Shield board )
///*****************************************************************
//------------------------------------------------------------------//
// Dipsw get Function
//------------------------------------------------------------------//
unsigned char dipsw_get(void)
{
    return (dipsw.read() & 0x0f);
}

//------------------------------------------------------------------//
// sensor Function
//------------------------------------------------------------------//
unsigned char sensor_inp(unsigned char mask)
{
    return (sensor_bin & mask); // 中
}

///*********************************************************************
// モジュール名 getCompileYear
// 処理概要     コンパイルした時の年を取得
// 引数　       __DATE__ のポインタ
// 戻り値       年
///*********************************************************************
int getCompileYear(const char *p)
{
    int i;

    i = atoi(p + 7);
    if (i < 1980 || i > 2107)
        i = 2019;

    return i;
}

///*********************************************************************
// モジュール名 getCompileMonth
// 処理概要     コンパイルした時の月を取得
// 引数　       __DATE__ のポインタ
// 戻り値       月
///*********************************************************************
int getCompileMonth(const char *p)
{
    int i, r;

    for (i = 0; i < 12; i++)
    {
        r = strncmp(monthStr + i * 3, p, 3);
        if (r == 0)
            return i + 1;
    }
    return 1;
}

///*********************************************************************
// モジュール名 getCompileDay
// 処理概要     コンパイルした時の日を取得
// 引数　       __DATE__ のポインタ
// 戻り値       日
///*********************************************************************
int getCompileDay(const char *p)
{
    int i;

    i = atoi(p + 4);
    if (i < 1 || i > 31)
        i = 1;

    return i;
}

///*********************************************************************
// モジュール名 getCompileHour
// 処理概要     コンパイルした時の時を取得
// 引数　       __TIME__ のポインタ
// 戻り値       時
///*********************************************************************
int getCompileHour(const char *p)
{
    int i;

    i = atoi(p);
    if (i < 0 || i > 23)
        i = 0;

    return i;
}

///*********************************************************************
// モジュール名 getCompilerMinute
// 処理概要     コンパイルした時の分を取得
// 引数　       __TIME__ のポインタ
// 戻り値       分
///*********************************************************************
int getCompilerMinute(const char *p)
{
    int i;

    i = atoi(p + 3);
    if (i < 0 || i > 59)
        i = 0;

    return i;
}

///*********************************************************************
// モジュール名 getCompilerSecond
// 処理概要     コンパイルした時の秒を取得
// 引数　       __TIME__ のポインタ
// 戻り値       秒
///*********************************************************************
int getCompilerSecond(const char *p)
{
    int i;

    i = atoi(p + 6);
    if (i < 0 || i > 59)
        i = 0;

    return i;
}

///*********************************************************************
// char型データの値をlong型変数に2進数で変換
// 引数　 unsigned char 変換元の8bitデータ
// 戻り値 unsigned long 変換先の変数(0～11111111) ※0か1しかありません
///*********************************************************************
unsigned long convertBCD_CharToLong(unsigned char hex)
{
    int i;
    unsigned long l = 0;

    for (i = 0; i < 8; i++)
    {
        l *= 10;
        if (hex & 0x80)
            l += 1;
        hex <<= 1;
    }

    return l;
}

///*********************************************************************
// クロスライン検出処理
// 戻り値 0:クロスラインなし 1:あり
///*********************************************************************
int check_crossline(void)
{
    unsigned char b;
    int ret;

    ret = 0;
    b = sensor_inp(MASK3_3);
    if (b == 0xe7)
    {
        ret = 1;
    }
    return ret;
}

///*********************************************************************
// 右ハーフライン検出処理
// 戻り値 0:なし 1:あり
///*********************************************************************
int check_rightline(void)
{
    unsigned char b;
    int ret;

    ret = 0;
    b = sensor_inp(MASK4_4);
    if (b == 0x0f || b == 0x1f || b == 0x3f || b == 0x7f)
    {
        ret = 1;
    }
    return ret;
}

///*********************************************************************
// 左ハーフライン検出処理
// 戻り値 0:なし 1:あり
///*********************************************************************
int check_leftline(void)
{
    unsigned char b;
    int ret;

    ret = 0;
    b = sensor_inp(MASK4_4);
    if (b == 0xf0 || b == 0xf8 || b == 0xfc || b == 0xfe)
    {
        ret = 1;
    }
    return ret;
}

///********************************************************************
// 指定した行数の８点を取得し、しきい値を自動で調整し2進数8ビットに変換する
// 引数：行数(0-119), しきい値, 差
// 戻り値：センサの８ビット
///********************************************************************
unsigned char shikiichi_henkan(int gyou, int s, int sa)
{
    int max, min, i, shiki;
    int d[8];
    int sa_7_6, sa_6_5, sa_5_4, sa_4_3, sa_3_2, sa_2_1, sa_1_0;
    unsigned char ret;

    d[7] = getImage(31, gyou);
    d[6] = getImage(43, gyou);
    d[5] = getImage(54, gyou);
    d[4] = getImage(71, gyou);
    d[3] = getImage(88, gyou);
    d[2] = getImage(105, gyou);
    d[1] = getImage(116, gyou);
    d[0] = getImage(128, gyou);

    min = max = d[0];
    for (i = 1; i < 8; i++)
    {
        if (max <= d[i])
        {
            max = d[i]; // 8個のうち、最大を見つける
        }
        if (min >= d[i])
        {
            min = d[i]; // 8個のうち、最小を見つける
        }
    }

    // 隣同士の差の絶対値
    sa_7_6 = abs(d[7] - d[6]);
    sa_6_5 = abs(d[6] - d[5]);
    sa_5_4 = abs(d[5] - d[4]);
    sa_4_3 = abs(d[4] - d[3]);
    sa_3_2 = abs(d[3] - d[2]);
    sa_2_1 = abs(d[2] - d[1]);
    sa_1_0 = abs(d[1] - d[0]);

    if (max >= s)
    {
        // 最大値がs以上なら、sをしきい値とする
        shiki = s;
    }
    else if (sa_7_6 >= sa || sa_6_5 >= sa || sa_5_4 >= sa ||
             sa_4_3 >= sa || sa_3_2 >= sa || sa_2_1 >= sa || sa_1_0 >= sa)
    {
        // 隣同士の差が１つでも「差」以上なら、８点の（最大値－最小値）×0.7 + 最小値　をしきい値とする
        shiki = (max - min) * 7 / 10 + min;
    }
    else
    {
        // 当てはまらなければ、しきい値を256とする、すなわちすべて0となる
        shiki = 256;
    }

    // d[7]～d[0]をbit7～bit0に割り当てる
    ret = 0;
    for (i = 7; i >= 0; i--)
    {
        ret <<= 1;
        ret |= (d[i] >= shiki ? 1 : 0);
    }

    return ret;
}

///********************************************************************
// イメージ領域のx,yの値(0-255)を取得
// 引数：x列数(0-159) , y行数(0-119)
// 戻り値：0～255
///********************************************************************
char getImage(int ix, int iy)
{
    return ImageData_B[ix + 160U * iy];
}

///********************************************************************
// ラインフラグを生成する関数
// 引数なし(自分でプログラムを変えてフラグを生成するために必要な行数を指定できるようにして　　初期６０行目)
// 戻り値：0～255
///********************************************************************
// void createLineFlag(int rowNum)
// {
//     volatile int crosslineWidth = 48;
//     volatile int centerWidth = 60;
//     volatile int centerRowNum = 45;

//     volatile int maxBrightness = 0;
//     volatile int brightnessThreshold = 0;

//     volatile int imageData[IMAGE_WIDTH] = {0};
//     volatile int centerData[IMAGE_WIDTH];

//     volatile int leftCount = 0;
//     volatile int rightCount = 0;
//     volatile int centerCount = 0;

//     volatile int crossCountThreshold = crosslineWidth - 1;
//     volatile int centerCountThreshold = 10;

//     // 最大輝度の取得と4行分の最大値を imageData に格納
//     for (int x = 0; x < IMAGE_WIDTH; x++)
//     {
//         int maxPixel = 0;
//         for (int y = rowNum; y < rowNum + 4; y++)
//         {
//             int value = getImage(x, y);
//             if (value > maxPixel)
//                 maxPixel = value;
//             if (value > maxBrightness)
//                 maxBrightness = value;
//         }
//         imageData[x] = maxPixel;
//     }

//     // 閾値を計算
//     brightnessThreshold = maxBrightness * 0.7;

//     // centerData に中心行の画像データを取得
//     for (int x = 0; x < IMAGE_WIDTH; x++)
//     {
//         centerData[x] = getImage(x, centerRowNum);
//     }

//     // 左ライン検出
//     for (int x = IMAGE_CENTER - crosslineWidth / 2; x < IMAGE_CENTER; x++)
//     {
//         if (imageData[x] > brightnessThreshold)
//             leftCount++;
//     }
//     lineflag_left = (leftCount > crossCountThreshold / 2);

//     // 右ライン検出
//     for (int x = IMAGE_CENTER; x < IMAGE_CENTER + crosslineWidth / 2; x++)
//     {
//         if (imageData[x] > brightnessThreshold)
//             rightCount++;
//     }
//     lineflag_right = (rightCount > crossCountThreshold / 2);

//     // クロスライン検出（両方検出されたら）
//     lineflag_cross = (lineflag_left && lineflag_right);

//     // センターライン検出
//     for (int x = IMAGE_CENTER - centerWidth / 2; x < IMAGE_CENTER + centerWidth / 2; x++)
//     {
//         if (centerData[x] > brightnessThreshold)
//             centerCount++;
//     }
//     lineflag_center = (centerCount > centerCountThreshold);
// }
volatile int crossCountThreshold;
volatile int centerRowNum;
void createLineFlag(int rowNum)
{
    static int crossDetectCount=0;
    volatile int crosslineWidth = 55; //48 クロスラインの検出に中心から何列のデータを使うか指定(コースの幅より外側のデータを使わないため)
    volatile int centerWidth = 40;    // 中心線があるかの検出に中心から何列のデータを使うか指定(中心線の幅数)

    if(pattern<=4)centerRowNum = 18;
    else centerRowNum = 25; // ラインを検出する行数

    volatile int brightnessThreshold = 0; // 明るさの閾値明るさは255段階になっていて閾値より下の値が来ていた場合は切り捨てる
    volatile int maxBrightness = 0;
    volatile int bigImageData[IMAGE_WIDTH][IMAGE_HEIGHT]; // 特定の一行のみの画像の明るさデータが格納される配列

    volatile int imageData[IMAGE_WIDTH];  // 特定の一行のみの画像の明るさデータが格納される配列
    volatile int centerData[IMAGE_WIDTH]; // 特定の一行のみの画像の明るさデータが格納される配列

    volatile int leftCount = 0;   // 画像の左側に閾値以上の値がどれくらいあるかをカウントする
    volatile int rightCount = 0;  // 画像の右側に閾値以上の値がどれくらいあるかをカウントする
    volatile int centerCount = 0; // 画像のセンターライン付近に閾値以上の値がどれくらいあるかをカウントする
    if(pattern<=4)crossCountThreshold = crosslineWidth - 25; 
    else crossCountThreshold = crosslineWidth - 3.2; // 画像のクロスラインのカウント数の閾値
    //volatile int crossCountThreshold=22;
    volatile int centerCountThreshold = 3;                // 画像のセンターラインのカウント数の閾値

    // if (pattern != 11)
    // {
    //     rowNum = 60;
    // }

    // imageDataに画像データを格納する
    for (int y = rowNum; y < rowNum + 4; y++)
    {
        for (int x = 0; x < IMAGE_WIDTH; x++)
        {
            bigImageData[x][y] = getImage(x, y);
            imageData[x] = 0;
            if (maxBrightness < bigImageData[x][y])
            {
                maxBrightness = bigImageData[x][y];
            }
            imageData[x] = getImage(x, rowNum);
        }
    }
   // brightnessThreshold = maxBrightness * 0.985;//1.0;//0.98;//84
   if(pattern<=4) brightnessThreshold = maxBrightness * 0.57;
   else brightnessThreshold = maxBrightness * 0.938;
    // 画像が暗いと(最大輝度が低いと)相対閾値も下がり、床の模様を拾ってハーフラインを誤検知する。
    // 通常の最大輝度は 255(閾値 239)で、本物のハーフラインはすべて 255 だった。下限を設ける
    // pattern 11 だけに適用する。クランクの検出(23)は、クロスラインのあとで誤検出の心配が小さく、
    // 暗い場所のクランクの印(最大輝度 140〜195)が下限 200 で全部 0 になり検出できなかった
    // (ログ data0015: 下限なしなら 23 の最初のフレームで右 27)
    // 22, 23, 52 にも適用する(下限は 200 ではなく 100 なので、暗い場所のクランクの印 140〜195 は見える)。
    // 真っ暗なちらつきのフレーム(最大輝度 58〜101)では、相対閾値が 54〜94 まで下がって床や画面全体が
    // 白と判定され、クロスの直後に右クランク(41)を誤検出した(ログ data0055@行 1009〜1017)
    if ((pattern == 11 || pattern == 22 || pattern == 23 || pattern == 52) && brightnessThreshold < LINE_BRIGHTNESS_MIN)
    {
        brightnessThreshold = LINE_BRIGHTNESS_MIN;
    }
    for (int y = rowNum; y < rowNum + 4; y++)
    {
        for (int x = 0; x < IMAGE_WIDTH; x++)
        {
            if (bigImageData[x][y] > imageData[x])
            {
                imageData[x] = bigImageData[x][y];
            }
        }
    }
    for (int x = 0; x < IMAGE_WIDTH; x++)
    {
        centerData[x] = getImage(x, centerRowNum);
    }

    // レフトライン検出処理
    for (int x = IMAGE_CENTER - crosslineWidth / 2; x < IMAGE_CENTER; x++) // 画像の中心-クロスラインの幅の半分(レフトラインの幅)から画像の中心まで
    {
        if (imageData[x] > brightnessThreshold) // その画素が閾値よりも大きい値が来ていたらカウント++
        {
            leftCount++;
        }
    }

    // leftCountがcrossCountThresholdの半分(レフトラインの判定基準)より多く判定されたらフラグtrue
    if (leftCount > crossCountThreshold / 2)
    {
        lineflag_left = true;
    }
    else
    {
        lineflag_left = false;
    }

    // ここからは自分で読んで理解して！

    //  ライトライン検出処理
    for (int x = IMAGE_CENTER; x < IMAGE_CENTER + crosslineWidth / 2; x++)
    {
        if (imageData[x] > brightnessThreshold)
        {
            rightCount++;
        }
    }

    if (rightCount > crossCountThreshold / 2)
    {
        lineflag_right = true;
    }
    else
    {
        lineflag_right = false;
    }
    // lineflag_left = leftCount > crossCountThreshold / 2;
    // lineflag_right = rightCount > crossCountThreshold / 2;

    // クロスライン判定(ライトラインとレフトラインが検出されてたらクロスライン判定)
    if (lineflag_right == true && lineflag_left == true)
    {
        lineflag_cross = true;
    }
    else
    {
        lineflag_cross = false;
    }
   

    // 中心線があるかの検出
    for (int x = IMAGE_WIDTH / 2 - centerWidth / 2; x < IMAGE_WIDTH / 2 + centerWidth / 2; x++)
    {
        if (centerData[x] > brightnessThreshold)
{
            centerCount++;
        }
    }

    if (centerCount > centerCountThreshold)
    {
        lineflag_center = true;

            centerCount++;
        }
    

    if (centerCount > centerCountThreshold)
    {
        lineflag_center = true;
    }else{
        lineflag_center = false;
    }

    // ログ用: 検出に使った値を保存する(閾値調整のデータ収集。走行には影響しない)
    lineDbgRow = rowNum;
    lineDbgMax = maxBrightness;
    lineDbgThr = brightnessThreshold;
    lineDbgLeft = leftCount;
    lineDbgRight = rightCount;
    lineDbgCenter = centerCount;
    lineDbgCrossThr = crossCountThreshold;
    // 縦方向の広がり: 行 8, 16, 24, 32, 40, 48 の、左右の窓(中心 ±crosslineWidth/2)の閾値超えの画素数
    for (int k = 0; k < LINE_DBG_ROWS; k++)
    {
        int rowY = 8 + k * 8;
        int cntL = 0;
        int cntR = 0;
        for (int x = IMAGE_CENTER - crosslineWidth / 2; x < IMAGE_CENTER; x++)
        {
            if (getImage(x, rowY) > brightnessThreshold)
            {
                cntL++;
            }
        }
        for (int x = IMAGE_CENTER; x < IMAGE_CENTER + crosslineWidth / 2; x++)
        {
            if (getImage(x, rowY) > brightnessThreshold)
            {
                cntR++;
            }
        }
        lineDbgRowLeft[k] = cntL;
        lineDbgRowRight[k] = cntR;
        // 中心線の窓(centerWidth)の同じ行。レーンチェンジで中心線が切れる位置の調査用
        int cntC = 0;
        for (int x = IMAGE_WIDTH / 2 - centerWidth / 2; x < IMAGE_WIDTH / 2 + centerWidth / 2; x++)
        {
            if (getImage(x, rowY) > brightnessThreshold)
            {
                cntC++;
            }
        }
        lineDbgRowCenter[k] = cntC;
    }
    for (int i = 0; i < LINE_DBG_IMAGE_N; i++)
    {
        lineDbgImage[i] = imageData[IMAGE_CENTER - crosslineWidth / 2 + i];
    }
    for (int i = 0; i < LINE_DBG_CENTER_N; i++)
    {
        lineDbgCenterData[i] = centerData[IMAGE_WIDTH / 2 - centerWidth / 2 + i];
    }
}
// 偏差を作る関数
// void createDeviation(void)
// {
//     volatile float brightnessThreshold = 0.75;   // 明るさの閾値倍率
//     volatile int minasDifferenceThreshold = -12; // 左側差分検出の閾値
//     volatile int plusDifferenceThreshold = 7;    // 右側差分検出の閾値

//     volatile int differenceThresholdY = 10; // 一行下との検出された場所による外れ値検出の閾値

//     volatile signed int allImageData[IMAGE_HEIGHT][IMAGE_WIDTH]; // 画像データが格納された配列
//     volatile signed int maxBrightness = 0;                       // 明るさの最大値

//     volatile signed int leftExceedingXPositions[IMAGE_HEIGHT][IMAGE_WIDTH];  // 左側の差分が検出された場所(添え字二個目は検出されたのの何個目かを表す)
//     volatile signed int leftExceedingXPositionsCount[IMAGE_HEIGHT];          // 左側の差分が検出された個数
//     volatile signed int rightExceedingXPositions[IMAGE_HEIGHT][IMAGE_WIDTH]; // 右側の差分が検出された場所(添え字二個目は検出されたのの何個目かを表す)
//     volatile signed int rightExceedingXPositionsCount[IMAGE_HEIGHT];         // 右側の差分が検出された個数

//     volatile signed int leftYDifference[IMAGE_HEIGHT][IMAGE_WIDTH];  // 左側の複数検出された差分の中心との距離
//     volatile signed int rightYDifference[IMAGE_HEIGHT][IMAGE_WIDTH]; // 右側の複数検出された差分の中心との距離

//     volatile signed int minLeftXDifference[IMAGE_HEIGHT];  // 左側の複数検出された差分の中でどれが一行下の中心と近いかを検出するための変数
//     volatile signed int minRightXDifference[IMAGE_HEIGHT]; // 右側の複数検出された差分の中でどれが一行下の中心と近いかを検出するための変数

//     volatile signed int rightCenterCount[IMAGE_HEIGHT]; // 右側の差分が検出された場所の何個目がセンターラインかを示す
//     volatile signed int leftCenterCount[IMAGE_HEIGHT];  // 左側の差分が検出された場所の何個目がセンターラインかを示す

//     volatile static signed int beforDeviationThreshold = 50;
//     // 変数の初期化
//     for (int y = 0; y < IMAGE_HEIGHT; y++)
//     {
//         leftExceedingXPositionsCount[y] = 0;
//         rightExceedingXPositionsCount[y] = 0;
//         minLeftXDifference[y] = 160;
//         minRightXDifference[y] = 160;
//     }

//     // getimageから配列に格納
//     for (int y = 0; y < IMAGE_HEIGHT; y++)
//     {
//         for (int x = 0; x < IMAGE_WIDTH; x++)
//         {
//             allImageData[y][x] = getImage(x, y);
//             if (allImageData[y][x] > maxBrightness) // 同時に最大光度も記録
//             {
//                 maxBrightness = allImageData[y][x];
//             }
//         }
//     }

//     // 最大光度×閾値以上の値だった場所は255にする(差分を大きくするために二値化に近い処理を行う)
//     for (int y = 0; y < IMAGE_HEIGHT; y++)
//     {
//         for (int x = 0; x < IMAGE_WIDTH; x++)
//         {
//             if (allImageData[y][x] > maxBrightness * brightnessThreshold)
//             {
//                 allImageData[y][x] = 255;
//             }
//         }
//     }

//     // 元データの特定ドットとその右隣のドットの光度の差分を検出する
//     for (int y = 0; y < IMAGE_HEIGHT; y++)
//     {
//         for (int x = 0; x < IMAGE_WIDTH; x++)
//         {
//             if (x < IMAGE_RIGHT_EDGE)
//             {
//                 difference[y][x] = allImageData[y][x] - allImageData[y][x + 1];
//             }
//             else
//             {
//                 difference[y][x] = 0;
//             }
//         }
//     }

//     // 差分が検出されたところが線の右端か左端かを判断してそれが何列目かを記録する
//     for (int y = 0; y < IMAGE_HEIGHT; y++)
//     {
//         for (int x = 0; x < IMAGE_WIDTH; x++)
//         {
//             if (difference[y][x] < minasDifferenceThreshold)
//             {
//                 leftExceedingXPositions[y][leftExceedingXPositionsCount[y]] = x;
//                 leftExceedingXPositionsCount[y]++;
//             }
//             if (difference[y][x] > plusDifferenceThreshold)
//             {
//                 rightExceedingXPositions[y][rightExceedingXPositionsCount[y]] = x;
//                 rightExceedingXPositionsCount[y]++;
//             }
//         }
//         if (leftExceedingXPositionsCount[y] == 0) // 検出された場所がなかったら中心付近の値を入れる
//         {
//             leftExceedingXPositions[y][leftExceedingXPositionsCount[y]] = 70;
//             leftExceedingXPositionsCount[y]++;
//         }
//         if (rightExceedingXPositionsCount[y] == 0)
//         {
//             rightExceedingXPositions[y][rightExceedingXPositionsCount[y]] = 90;
//             rightExceedingXPositionsCount[y]++;
//         }
//     }

//     // 画像の一番下の行は検出された場所の一つ目を中心とする
//     leftCenterCount[IMAGE_BOTTOM_EDGE] = 0;
//     rightCenterCount[IMAGE_BOTTOM_EDGE] = 0;

//     // 画像の一番下から数行は差分が検出された場所を真ん中辺りにする
//     for (int y = IMAGE_BOTTOM_EDGE; y > IMAGE_BOTTOM_EDGE - 1; y--)
//     {
//         leftExceedingXPositions[y][0] = IMAGE_CENTER - 10;
//         rightExceedingXPositions[y][0] = IMAGE_CENTER + 10;
//     }

//     // 下から順番に一番下の行の中心線からどの検出された点が一番近いかを検出し、一番近かったものをセンターラインとする
//     for (int y = IMAGE_BOTTOM_EDGE - 1; y >= 0; y--)
//     {
//         for (int count = 0; count < leftExceedingXPositionsCount[y]; count++)
//         {
//             // 検出されたポイントの個数のcount個目の一列下のセンターラインの検出場所との差＝検出されたポイントの個数のcount個目のX座標-一列下の既に検出された中心の場所
//             leftYDifference[y][count] = abs(leftExceedingXPositions[y][count] - leftExceedingXPositions[y + 1][leftCenterCount[y + 1]]);
//             if (leftYDifference[y][count] < minLeftXDifference[y])
//             {
//                 // 差分の最小値を記録
//                 minLeftXDifference[y] = leftYDifference[y][count];
//                 // 検出されたポイントの何個目が中心かを記録
//                 leftCenterCount[y] = count;
//             }
//         }
//         for (int count = 0; count < rightExceedingXPositionsCount[y]; count++)
//         {
//             rightYDifference[y][count] = abs(rightExceedingXPositions[y][count] - rightExceedingXPositions[y + 1][rightCenterCount[y + 1]]);
//             if (rightYDifference[y][count] < minRightXDifference[y])
//             {
//                 minRightXDifference[y] = rightYDifference[y][count];
//                 rightCenterCount[y] = count;
//             }
//         }
//     }

//     // 検出された中心線の場所が一列下の中心線との差分が閾値以上だったら外れ値として一列下の値を代入する
//     for (int y = IMAGE_BOTTOM_EDGE - 10; y > 0; y--)
//     {
//         if (abs(leftExceedingXPositions[y][leftCenterCount[y]] - leftExceedingXPositions[y - 1][leftCenterCount[y - 1]]) > differenceThresholdY)
//         {
//             leftExceedingXPositions[y - 1][leftCenterCount[y - 1]] = leftExceedingXPositions[y][leftCenterCount[y]];
//         }
//         if (abs(rightExceedingXPositions[y][rightCenterCount[y]] - rightExceedingXPositions[y - 1][rightCenterCount[y - 1]]) > differenceThresholdY)
//         {
//             rightExceedingXPositions[y - 1][rightCenterCount[y - 1]] = rightExceedingXPositions[y][rightCenterCount[y]];
//         }
//     }

//     // 最終的な画像の中心と中心線のずれ(偏差)をグローバル変数に代入
//     allDeviation[IMAGE_HEIGHT - 1] = 0;
//     for (int y = IMAGE_HEIGHT - 2; y > 1; y--)
//     {
//         leftDeviation[y] = IMAGE_CENTER - leftExceedingXPositions[y][leftCenterCount[y]];
//         rightDeviation[y] = IMAGE_CENTER - rightExceedingXPositions[y][rightCenterCount[y]];
//         allDeviation[y] = leftDeviation[y] + rightDeviation[y];
//         if (abs(allDeviation[y + 1] - (IMAGE_CENTER - (leftExceedingXPositions[y][leftCenterCount[y]] + rightExceedingXPositions[y][rightCenterCount[y]]) / 2)) < beforDeviationThreshold)
//         {
//             allDeviation[y] = IMAGE_CENTER - (leftExceedingXPositions[y][leftCenterCount[y]] + rightExceedingXPositions[y][rightCenterCount[y]]) / 2;
//         }
//         else
//         {
//             allDeviation[y] = allDeviation[y + 1];
//         }
//         // if (resetFlag == true)
//         // {
//         //     resetFlag = false;
//         //     allDeviation[y] = IMAGE_CENTER - (leftExceedingXPositions[y][leftCenterCount[y]] + rightExceedingXPositions[y][rightCenterCount[y]]) / 2;
//         // }
//     }
// }

void edgeTracerArrey(void)//偏差(allDivisionを作成する関数
{
    //---宣言---//
    //-----:カメラデータを格納する不揮発性変数宣言:-----//
    volatile int IMAGE_rawData[IMAGE_HEIGHT][IMAGE_WIDTH]; // カメラから取得した生データを格納しておく変数

    //-----:光量制御系不揮発性変数宣言:-----//
    volatile int LUX_maxData = 0;                         // 検出した中で最も明るいときの数値を記録する変数 １ループごとにリセットするため０を代入
    volatile float LUX_tuningValue = 0.75;                // 検出した微妙な光度を調整する際に使用する倍率変数
    volatile int LUX_diffData[IMAGE_HEIGHT][IMAGE_WIDTH]; // 差分を格納しておくための配列

    //-----:差分制御系不揮発性変数宣言:-----//
    volatile signed int DIFF_rightDiffCalckValue = 10;                   // 右側差分の検出開始光量
    volatile signed int DIFF_leftDiffCalckValue = -10;                   // 左側差分の検出開始光量
    volatile signed int DIFF_rightDiffCnt[IMAGE_HEIGHT];                 // 右側差分の検出回数
    volatile signed int DIFF_leftDiffCnt[IMAGE_HEIGHT];                  // 左側差分の検出回数
    volatile signed int DIFF_rightDiffPoint[IMAGE_HEIGHT][IMAGE_WIDTH];  // 右側差分の検出位置(添え字の二つ目はいくつめの検出された差分なのかを記録する)
    volatile signed int DIFF_leftDiffPoint[IMAGE_HEIGHT][IMAGE_WIDTH];   // 左側差分の検出位置(添え字の二つ目はいくつめの検出された差分なのかを記録する)
    volatile signed int DIFF_rightCenterDiff[IMAGE_HEIGHT][IMAGE_WIDTH]; // 右側の右側差分がどれだけ中心から離れているかを記録
    volatile signed int DIFF_leftCenterDiff[IMAGE_HEIGHT][IMAGE_WIDTH];  // 左側の左側差分がどれだけ中心から離れているかを記録
    volatile signed int DIFF_heightDeffParameter = 10;                   // 一行したとの外れ値の記録

    //-----:差分計算用不揮発性変数宣言:-----/
    volatile int CALK_cntLeftCenterValue[IMAGE_HEIGHT];  // 検出地点を記録し、その何個目が中心線かどうかを演算するための変数
    volatile int CALK_cntRightCenterValue[IMAGE_HEIGHT]; // 検出地点を記録し、その何個目が中心線かどうかを演算するための変数
    volatile int CALK_nearCenterLeftdiff[IMAGE_HEIGHT];  // 左側検出地点から最も中心に近い差分がどこなのかを記録するための変数
    volatile int CALK_nearCenterRightdiff[IMAGE_HEIGHT]; // 右側検出地点から最も中心に近い差分がどこなのかを記録するための変数

    volatile static signed int beforDeviationThreshold = 50;//閾値的な

    //---メインコード---//

    // 初期化
    for (int h = 0; h < IMAGE_HEIGHT; h++)
    {
        CALK_nearCenterLeftdiff[h] = 160;
        CALK_nearCenterRightdiff[h] = 160;
        DIFF_rightDiffCnt[h] = 0;
        DIFF_leftDiffCnt[h] = 0;
    }

    // カメラが検出したデータが格納されている"getImage"を関数内二次元配列へ格納する
    for (int height = 0; height < IMAGE_HEIGHT; height++) // 縦のループ
    {
        for (int width = 0; width < IMAGE_WIDTH; width++) // 横のループ
        {
            IMAGE_rawData[height][width] = getImage(width, height); // 生データを関数内配列へ
            if (IMAGE_rawData[height][width] > LUX_maxData)                     // もし配列のある一点の情報が過去に記録した最大光度よりも大きい場合
            {
                LUX_maxData = IMAGE_rawData[height][width]; // その光度を関数内変数へ記録
            }
        }
    }

    //---この時点で最大光度の記録と生データの格納が完了---//

    // 微妙な数値の光量を、差分を大きくして制御しやすいように大きい数値に変換する
    for (int height = 0; height < IMAGE_HEIGHT; height++) // 縦のループ
    {
        for (int width = 0; width < IMAGE_WIDTH; width++) // 横のループ
        {
            if (IMAGE_rawData[height][width] > LUX_maxData * LUX_tuningValue) // もし検出した数値の方が、閾値(最大光度と光度調整倍率を掛けた値)よりも高かった場合
            {
                IMAGE_rawData[height][width] = 255; // カメラが認識できる最大の光度に変換(二値化)
            }
        }
    }

    //---この時点で光量の調整が完了---//

    // 右端から順番に、今の列とその次の列の光量の差を格納する
    for (int height = 0; height < IMAGE_HEIGHT; height++) // 縦のループ
    {
        for (int width = 0; width < IMAGE_WIDTH; width++) // 横のループ
        {
            if (width < IMAGE_RIGHT_EDGE) // もし右端の行の位置に処理位置が未達であったら
            {
                LUX_diffData[height][width] = IMAGE_rawData[height][width] - IMAGE_rawData[height][width + 1]; // 今の処理位置とその次の列の光度差分を差分として記録する
            }
            else
            {
                LUX_diffData[height][width] = 0; // すべて処理が終わったら0を入れる
            }
        }
    }

    //---この時点で差分の記録が完了---//

    // 差分の検出された位置を記録する
    for (int height = 0; height < IMAGE_HEIGHT; height++) // 縦のループ
    {
        for (int width = 0; width < IMAGE_WIDTH; width++) // 横のループ
        {
            if (LUX_diffData[height][width] > DIFF_rightDiffCalckValue) // もし左側検出の光量よりも差分の光量の方が小さい、要するにマイナスデータ、中心から左側だったら
            {
                DIFF_leftDiffPoint[height][DIFF_leftDiffCnt[height]] = width; // 処理中の行に対して検出された位置を記録する
                DIFF_leftDiffCnt[height]++;                                  // 右側で検出された回数を増加させる
            }
            if (LUX_diffData[height][width] < DIFF_leftDiffCalckValue) // もし右側検出の光量よりも差分の光量の方が小さい、要するにプラスデータ、中心から右側だったら
            {
                DIFF_rightDiffPoint[height][DIFF_rightDiffCnt[height]] = width; // 処理中の行に対して検出された位置を記録する
                DIFF_rightDiffCnt[height]++;                                     // 左側で検出された回数を増加させる
            }
        }
    }
    for (int height = 0; height < IMAGE_HEIGHT; height++) // 縦のループ
    {
        for (int width = 0; width < IMAGE_WIDTH; width++) // 横のループ
        {
            if (DIFF_leftDiffCnt[height] == 0) // もし検出されなかった場合
            {
                DIFF_leftDiffPoint[height][DIFF_leftDiffCnt[height]] = 70; // 検出地点を中心付近に代入する
                DIFF_leftDiffCnt[height]++;//検出回数を増加させる
            }
            if (DIFF_rightDiffCnt[height] == 0) // 以下同
            {
                DIFF_rightDiffPoint[height][DIFF_rightDiffCnt[height]] = 90;
                DIFF_rightDiffCnt[height]++;
            }
        }
    }

    // この時点で差分の検出された位置の記録が完了

    // 画像の一番下の行は初回検出地点を中心とする
    CALK_cntLeftCenterValue[IMAGE_BOTTOM_EDGE] = 0;
    CALK_cntRightCenterValue[IMAGE_BOTTOM_EDGE] = 0;

    // 一番下の行に対して強制的に偏差位置合わせを行う
    DIFF_leftDiffPoint[IMAGE_BOTTOM_EDGE][0] = IMAGE_CENTER - 10;  // 左側差分の始まりをセンターから左へ7ずれた位置
    DIFF_rightDiffPoint[IMAGE_BOTTOM_EDGE][0] = IMAGE_CENTER + 10; // 右側差分の始まりをセンターから右へ7ずれた位置

    // 中心線検出のための左側と右側の偏差位置を演算し、最も中心に近い(要するに正しいであろう)差分点を演算する
    for (int height = IMAGE_HEIGHT - 2; height >= 0; height--) // もし、現在の検証位置がカメラの認識範囲の限界に達していなかった場合これを繰り返す
    {
        for (int cnt = 0; cnt < DIFF_leftDiffCnt[height]; cnt++) // もし、差分の検出回数よりも検証回数が少なかった場合これを繰り返す
        {
            DIFF_leftCenterDiff[height][cnt] = abs(DIFF_leftDiffPoint[height][cnt] - DIFF_leftDiffPoint[height + 1][CALK_cntLeftCenterValue[height + 1]]); // すでに検出した差分及び一行下との差分の差を求め、もっとも中心に近い左側差分を検証する
            if (DIFF_leftCenterDiff[height][cnt] < CALK_nearCenterLeftdiff[height])                                                                        // もし過去に記録した中心との距離が最も近い差分位置よりも今回検証したときのほうが中心に近かったら
            {
                CALK_nearCenterLeftdiff[height] = DIFF_leftCenterDiff[height][cnt]; // 最も中心に近い差分の位置情報を更新する
                CALK_cntLeftCenterValue[height] = cnt;                              // 何個目の場所が中心線なのかを記録する
            }
        }
        for (int cnt = 0; cnt < DIFF_rightDiffCnt[height]; cnt++)//もしも一回も検出が行われていなかった場所があった場合
        {
            DIFF_rightCenterDiff[height][cnt] = abs(DIFF_rightDiffPoint[height][cnt] - DIFF_rightDiffPoint[height + 1][CALK_cntRightCenterValue[height + 1]]);
            if (DIFF_rightCenterDiff[height][cnt] < CALK_nearCenterRightdiff[height])
            {
                CALK_nearCenterRightdiff[height] = DIFF_rightCenterDiff[height][cnt];
                CALK_cntRightCenterValue[height] = cnt;
            }
        }
    }

    // この時点で、検出された多数の差分から最も中心に近い差分を記録

    // あまりにも差分座標がずれすぎていた場合は、一個前の差分の座標を使用する
    for (int height = IMAGE_BOTTOM_EDGE - 10; height > 0; height--)
    {
        if (abs(DIFF_leftDiffPoint[height][CALK_cntLeftCenterValue[height]] - DIFF_leftDiffPoint[height - 1][CALK_cntLeftCenterValue[height - 1]]) > DIFF_heightDeffParameter)//もしも検出された差分点がひとつ前の点と比べて10個分離れていた場合
        {                                                                                                                                      
            DIFF_leftDiffPoint[height - 1][CALK_cntLeftCenterValue[height - 1]] = DIFF_leftDiffPoint[height][CALK_cntLeftCenterValue[height]]; // 下で検出された差分点を割り当てる
        }
        if (abs(DIFF_rightDiffPoint[height][CALK_cntRightCenterValue[height]] - DIFF_rightDiffPoint[height - 1][CALK_cntRightCenterValue[height - 1]]) > DIFF_heightDeffParameter)//以下同
        {
            DIFF_rightDiffPoint[height - 1][CALK_cntRightCenterValue[height - 1]] = DIFF_rightDiffPoint[height][CALK_cntRightCenterValue[height]];
        }
    }

    //この時点で差分がずれすぎていた場合の修正処置が完了
    
    //センターラインの変数へ右側と左側差分から求めたセンターラインの場所を保存する
    allDeviation[IMAGE_HEIGHT - 1] = 0;
    for (int height = IMAGE_HEIGHT - 2; height > 1; height--)//すべての高さの場所に対して
    {
        leftDeviation[height] = IMAGE_CENTER - DIFF_leftDiffPoint[height][CALK_cntLeftCenterValue[height]];//左側差分点の処理
        rightDeviation[height] = IMAGE_CENTER - DIFF_rightDiffPoint[height][CALK_cntRightCenterValue[height]];//右側差分点の処理
        allDeviation[height] = leftDeviation[height] + rightDeviation[height];//右と左の差分点の真ん中を求めて、センターラインを見つけて保存をする
        if (abs(allDeviation[height + 1] - (IMAGE_CENTER - (DIFF_leftDiffPoint[height][CALK_cntLeftCenterValue[height]] + DIFF_rightDiffPoint[height][CALK_cntRightCenterValue[height]]) / 2)) < beforDeviationThreshold)
        {
            allDeviation[height] = IMAGE_CENTER - (DIFF_leftDiffPoint[height][CALK_cntLeftCenterValue[height]] + DIFF_rightDiffPoint[height][CALK_cntRightCenterValue[height]]) / 2;
        }
        else
        {
            allDeviation[height] = allDeviation[height + 1];//様子がおかしかったら、高さが一つ下のセンターラインの差分点をセンターライン変数に割り当てる
        }
    }
    //ここまででallDevisionに対して偏差を割り当てることが完了

    //----------------------------------------------------
    //end of file edgeTracerArrey
    //----------------------------------------------------
}

// void createMotorVal(void)
// {
//     volatile signed int accelerationBrakeGain = 12;
//     volatile signed int targetSpeed = 53;
//     volatile signed int neutralThrottle = 60;
//     volatile signed int brakeThrottle = 0;

//     volatile signed int limitAcceleration = 3;
//     if (targetSpeed < encoder.getCnt())
//     {
//         leftMotor = MAX_MOTOR_POWER - encoderAcceleration * accelerationBrakeGain;
//         rightMotor = MAX_MOTOR_POWER - encoderAcceleration * accelerationBrakeGain;
//     }
//     else
//     {
//         leftMotor = MAX_MOTOR_POWER;
//         rightMotor = MAX_MOTOR_POWER;
//     }
// if (encoder.getCnt() >= targetSpeed)
// {
// leftMotor = neutralThrottle;
// rightMotor = neutralThrottle;

// if (encoderAcceleration >= limitAcceleration)
// {
// leftMotor -= brakeThrottle;
// rightMotor -= brakeThrottle;
//}
//}
//}

void createMotorVal(void)
{
    volatile signed int accelerationBrakeGain = 3;
    volatile signed int targetSpeed = 60;
    volatile signed int neutralThrottle = 60;
    volatile signed int brakeThrottle = 0;

    volatile signed int limitAcceleration = 3;
    leftMotor = MAX_MOTOR_POWER - encoderAcceleration * accelerationBrakeGain;
    rightMotor = MAX_MOTOR_POWER - encoderAcceleration * accelerationBrakeGain;

    if (encoder.getCnt() >= targetSpeed)
    {
        leftMotor = neutralThrottle;
        rightMotor = neutralThrottle;

        if (encoderAcceleration >= limitAcceleration)
        {
            leftMotor = brakeThrottle;
            rightMotor = brakeThrottle;
        }
    }
}

void createBrakeMotorVal(int targetSpeed)
{
    volatile signed int largeSpeedThreshold = 10;
    volatile signed int mediumSpeedThreshold = 3;
    volatile signed int neutralThrottle = 80;
    volatile signed int acceleratedThrottle = 100;

    float encoderBrakeGain = 7;
    volatile signed int deviationTargetSpeed = encoder.getCnt() - targetSpeed;

    if (encoder.getCnt() >= targetSpeed + largeSpeedThreshold)
    {
        leftBrakeMotor = -100;
        rightBrakeMotor = -100;
    }
    else if (encoder.getCnt() >= targetSpeed + mediumSpeedThreshold)
    {
        leftBrakeMotor = neutralThrottle - deviationTargetSpeed * encoderBrakeGain;
        rightBrakeMotor = neutralThrottle - deviationTargetSpeed * encoderBrakeGain;
    }
    else if (encoder.getCnt() >= targetSpeed)
    {
        leftBrakeMotor = neutralThrottle;
        rightBrakeMotor = neutralThrottle;
    }
    else
    {
        leftBrakeMotor = acceleratedThrottle;
        rightBrakeMotor = acceleratedThrottle;
    }
}
void createHandleVal(void)
{
    volatile signed int highSpeed = 100;
    volatile signed int middleSpeed = 100;

    volatile signed int limitSpeed = 100;

    float straightCurveGain = 0.37;
    float middleCurveGain = 0.5;
    float bigCurveCurveGain = 0.5;

    float middleEncoderGain = 0.7;
    float bigEncoderGain = 0.7;

    float middleConstEncoderGain = 28;
    float bigConstEncoderGain = 25;

    volatile signed int straightDeviation = 0;
    volatile signed int middleCurveDeviation = 100;
    volatile signed int bigCurveDeviation = 100;

    volatile signed int farTraceLine = 40;
    volatile signed int midTraceLine = 40;
    volatile signed int nearTraceLine = 53;

    float midDifferenceGain = 0.2;
    float bigDifferenceGain = 0.7;

    volatile signed int traceLine;
    if (encoder.getCnt() >= highSpeed)
    {
        traceLine = farTraceLine;
    }
    else if (encoder.getCnt() >= middleSpeed)
    {
        traceLine = midTraceLine;
    }
    else
    {
        traceLine = nearTraceLine;
    }

    volatile signed int centerTraceLine = traceLine + 20;
    volatile signed int frontTraceLine = 110;

    deviationDifference = 0 /*abs(allDeviation[frontTraceLine] - allDeviation[traceLine])*/;
    // int allDeviationWa = 0;
    // for (int i = traceLine; i < frontTraceLine; i++)
    // {
    //     allDeviationWa += allDeviation[i];
    // }
    // deviationDifference = abs(allDeviationWa);

    if (abs(allDeviation[traceLine]) <= straightDeviation)
    {
        handleVal = 0;
    }
    else if (abs(allDeviation[traceLine]) <= middleCurveDeviation)
    {
        // if (encoder.getCnt() >= limitSpeed)
        // {
        handleVal = allDeviation[traceLine] * straightCurveGain;

        // }
        // else
        // {
        //     handleVal = allDeviation[traceLine] * abs(middleCurveGain + middleConstEncoderGain + deviationDifference * differenceGain);
        // }
    }
    else if (deviationDifference <= bigCurveDeviation)
    {
        // if (encoder.getCnt() >= limitSpeed)
        // {
        // handleVal = (allDeviation[traceLine]) * abs(encoder.getCnt() * middleEncoderGain + middleConstEncoderGain) / 100;
        // }
        // else
        // {
        handleVal = allDeviation[traceLine] * middleCurveGain;
        // }
    }
    else
    {
        // if (encoder.getCnt() >= limitSpeed)
        // {
        handleVal = (allDeviation[traceLine]) * abs(encoder.getCnt() * bigEncoderGain + deviationDifference) / 100;
        // }
        // else
        // {
        handleVal = allDeviation[traceLine] * bigCurveCurveGain;
        // }
    }
}

void easyCreateDeviation(int rowNum)
{

    for (int x = 0; x < IMAGE_WIDTH; x++)
    {
        easyImageData[x] = getImage(x, rowNum);
    }

    for (int x = 0; x < IMAGE_WIDTH - 1; x++)
    {
        easyDifference[x] = easyImageData[x] - easyImageData[x + 1];
    }

    int count = 0;
    for (int x = 0; x < IMAGE_WIDTH - 1; x++)
    {
        if (easyDifference[x] < 0)
        {
            easyDifferencePoint[count] = x;
            count++;
        }
    }

    int min = IMAGE_WIDTH;
    for (int c = 0; c < count; c++)
    {
        if (abs(easyDifferencePoint[c] - IMAGE_CENTER) < min)
        {
            min = abs(easyDifferencePoint[c] - IMAGE_CENTER);
            easyDeviation = easyDifferencePoint[c] - IMAGE_CENTER;
        }
    }
}


void komatsuHensa(void)
{

    int imageData[160]; // 画像データ
    int sabun[160];     // 差分データ

    int sabunCount = 0; // 差分が-50を超えた回数
    int sabunX[160];

    for (int x = 0; x < 160; x++)
    {
        imageData[x] = getImage(x, 60);
    }

    for (int x = 0; x < 159; x++)
    {
        sabun[x] = imageData[x] - imageData[x + 1];

        if (sabun[x] < -50)
        {
            sabunX[sabunCount] = x; // sabunXに差分が開いた時のX座標を格納
            sabunCount++;
        }
    }

    minIndex = 0;

    for (int x = 0; x < sabunCount; x = x + 1) // 80に一番近い値を求める
    {
        if (abs(minIndex - 80) > abs(sabunX[x] - 80))
        {
            minIndex = sabunX[x];
        }
    }

    minIndex = minIndex - 80;
}

//------------------------------------------------------------------//
// End of file
//------------------------------------------------------------------//

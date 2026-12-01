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
//==================================================================//
// ★ 大会当日にいじる設定 ★  (ここから「★ ここまで ★」の行まで)
//
// ・値を変えて書き込めば、ほかの場所を探さなくてよい
// ・一度に変えるのは 1 つだけ。少しずつ変えて、走らせて、ログを見る
// ・【いじってよい】  … 当日の様子で変えてよい値。目安を書いてある
// ・【基本いじらない】… 理由があってこの値にしている。変えるなら相談してから
//
// 目安に出てくる「速さ」は、エンコーダの値(ログの 6 列目 encoder)。
// 速い版で直線 37〜39、安全版で 33〜35、クランクに入る直前は 23〜28 くらい
//==================================================================//

// ---- 光の加減(線の見え方) ----------------------------------------
// しきい値 = 地面の明るさ + (線の明るさ - 地面の明るさ) × TH_RATIO。これより明るい画素を「線」とみなす。
// ログ(CSV)の 177 列目がしきい値、178 列目が線の明るさ、179 列目が地面の明るさ。これでその会場の明るさが分かる。
// いつもの練習場(白い照明): 線 250〜255、地面 109〜118、しきい値 220〜229
// ※ このしきい値は、クロス・ハーフ・クランクの判定と、レーン後・クランク後の線の追いかけに使う。
//   ふだんのライントレースの舵は「となりの画素との明るさの差」で線の端を見ているので、ここを変えても舵はほとんど変わらない
#define TH_RATIO 0.80f      // 【いじってよい】下げるほど線を拾いやすい。
                            //   クロスやハーフを読み落とす・線が暗く映る(178 列目が 230 より低い) → 0.75。それでもだめなら 0.70
                            //   何もないところでハーフ・クロスと読む(地面がテカる、179 列目が 150 より高い) → 0.85
                            //   0.70 未満・0.90 より上はやめる(ノイズを拾う / 線を見落とす)
#define TH_FRAME_MIN 0.60f  // 【基本いじらない】そのコマの線がいつもの 0.75 倍以上の明るさなら、そのコマに合わせてしきい値を下げる(暗い会場・暖色系の照明対策)
                            //   0.75 では、昼すぎに右クランクの手前で線が 180〜210 と暗く映ったとき(いつもは 255)しきい値が下がらず、線を見落としてクランクを読めなかった
                            //   (data0373, 0374, 0378)。0.60 にしても、過去のログで余計な帯は増えず、線を見落とすコマは半分になった
#define TH_MAX_MIN 190      // 【基本いじらない】線の明るさの平均をこれより下げない(下り坂の影でノイズを拾った対策。元は 215)

// ---- アクセル(速さ) ------------------------------------------------
#define SPD_TARGET_ENC 31.0f    // 【いじってよい】直線のふだんの速さの目標。1 上げると 1 周 約 0.4 秒速くなる(35 → 39 で 26.6 秒 → 24.9 秒)。
                                //   【絶対完走版】25.6 秒の安定版(lv6i: クランクの向きの直し入り)から、直線 34 → 31・ブレーキ 35 → 32・カーブの上限 37/30 → 34/27・
                                //   区間の上限の追加 +5 → 0・カーブの出力の下限 86 → 82 に下げ、揺れ止め TRACE_D 0.4 → 0.6(速い版 lv4u24 と同じ)。
                                //   クランク・レーンチェンジに入る速さ(26 / 21)は、曲がり方が変わらないようにそのまま
                                //   【安定版(26 秒くらい)】23.97 秒の版(lv4u9)から速さだけを下げた: 直線 37 → 34、ブレーキ 38 → 35、カーブの上限 41/33 → 37/30、
                                //   カーブの出力 CURVE_K 0.05 → 0.10・下限 92 → 86、区間の上限の追加 +14 → +5、クランクに入る速さ 28 → 26、レーン 22 → 21
                                //   直線の一番速い速さを抑える(44 → 37、ブレーキ 45 → 38)。クロスに速さ 40〜41 で入ると、クランクの手前のブレーキで
                                //   カメラの映像が白く飛び、右クランクを曲がれなかった(data0363, 0373, 0374, 0378, 0380)。30 で入った data0381 は映像もきれいで曲がれた。
                                //   コースに頼らず、どのクロスにも速すぎる速さで入らないようにする
                                //   1 周 1 秒縮めるため、速さを 4〜5% 上げた: 直線 42 → 44、ブレーキ 43 → 45、区間の上限 +10 → +14、カーブの上限 39/32 → 41/33
                                //   (lv4q までの値に戻すなら 42 / 43 / 10 / 39 / 32)
                                //   エンコーダを直したら同じ値でも遅くなったので 39 → 42 に上げた。ブレーキ(40)のままだと 40 で止められて目標に届かないので、ブレーキも 43 にした
                                //   35 = 安全版、39 = 最速版。カーブで落ちるなら 1 ずつ下げる。40 以上は試していない
                                //   電池が冷たいと、同じ値でも 1 周 0.5 秒くらい遅い
#define SPD_MOTOR_MAX 99        // 【いじってよい】出力の上限(%)。安全版 92、最速版 99。充電したての電池で速すぎるときは 92〜95 に下げる
#define SPD_MOTOR_MIN 50        // 【基本いじらない】出力の下限(%)。下げると上り坂で止まりそうになる
#define DOWNHILL_OVER 3.0f      // 【安定版】速さがブレーキの速さをこれ以上こえたら下り坂とみなし、出力の下限を下げる
#define DOWNHILL_MOTOR_MIN 20.0f // 【安定版】下り坂の出力の下限(%)。0 = 惰性。逆転はしない
#define SPD_DOWNHILL_BACK 0.2f  // 速さが戻ったあと、出力を下限 50 へ戻す速さ(1ms あたり %)
#define ZONE_CAP_ADD 0.0f      // 【いじってよい】クランク・レーンチェンジのあとなどの区間の出力の上限(84〜92%)を、まとめてこれだけ上げる。
                                //   0 にすると前と同じ。data0339(25.64 秒)は出力がこの上限に張り付いて、速さの目標(42)まで届いていなかった。
                                //   +5 で 1 周 約 25.3 秒(data0340)、+8 で 24.99 秒(data0342)。もっと速くするため 10 にした
                                //   カーブで落ちるなら 3 に下げる。速さの上限はエンコーダ(SPD_TARGET_ENC・カーブの上限)でも決まっている
// 電池補正: 直線で「速さ ÷ 出力」を測って電池の強さを見る(元気な電池 0.35〜0.36、data0316 の弱った電池 0.295)。
// 電池が弱いときだけ、区間の出力の上限・カーブの出力の上限・上り坂の出力の上限を、弱ったぶんだけ引き上げる。
// 上限が出力で決まっていたので、電池が弱いと上限に張り付いて遅かった(data0316: 出力 85〜89 で速さ 25.7、元気な 0285 は 31.5。1 周 27.6 秒)。
// 速すぎるときのブレーキはエンコーダの速さで決まっているので、引き上げても速さの上限は変わらない。電池が元気なときは何も変えない
#define BATT_K_REF 0.34f        // 【基本いじらない】これより弱い電池だけ補正する(元気な電池は 0.35〜0.36。0.34 にして、元気な電池ではほぼ補正なし: 過去の速い走りで平均 1.00〜1.01 倍)
#define BATT_COMP_MAX 1.15f     // 【いじってよい】上限を最大で何倍まで引き上げるか。1.0 にすると補正なし(前と同じ)。電池が弱い日に遅いなら 1.20
#define BATT_K_ALPHA 0.0005f    // 【基本いじらない】電池の強さの移動平均の係数(直線を走った時間で 約 2 秒)

// ---- ブレーキ ------------------------------------------------------
#define SPD_BRAKE_ENC 32        // 【いじってよい】速さがこれを超えたら強いブレーキ(下り坂など)。SPD_TARGET_ENC + 1 くらいにする。
                                //   安全版 36、最速版 40。下り坂のあとのカーブで落ちるなら 1〜2 下げる
#define ZONE_BRAKE_ENC 32       // 【いじってよい】SPD_BRAKE_ENC と同じ値にしておく(もう 1 つのブレーキの入り口)
#define CRANK_APPROACH_ENC 26   // 【いじってよい】クランクで曲がり始めるときの速さ。クロスを読んだら、この速さまでブレーキ(case 22・23)。
                                //   完走した回の曲がり始めは 23〜28。29〜30 にしたら曲がり始めが奥になって外へ落ちた(data0236, 0237)。
                                //   安全版 26、最速版 28。クランクで外の白線に寄る・落ちるなら 1 下げる
#define LANE_APPROACH_ENC 21    // 【いじってよい】レーンチェンジで曲がり始めるときの速さ。ハーフを読んだら、この速さまでブレーキ(case 52・53)。
                                //   完走した回は 20〜24。いちばん安全な版は 21。レーンチェンジでふくらむなら 1 下げる

// ---- カーブ --------------------------------------------------------
// カメラの遠くの行(10 行目)のずれ(ログの 188 列目 ÷ 10)でカーブのきつさを見て、速さの上限を決める。
// 場所や時間は見ていないので、どのコースでも同じように効く。
// 遠くのずれが CURVE_SPD_FROM 以下 → 上限なし。CURVE_SPD_TO 以上 → 上限 CURVE_SPD_LO。その間は CURVE_SPD_HI から CURVE_SPD_LO へだんだん下がる
// 練習コースの右クランク後の S 字(R450 の連続)は、遠くのずれが 60〜75 になる
#define CURVE_SPD_FROM 40       // 【いじってよい】遠くのずれがこれより大きいと減速し始める。ゆるいカーブでも落ちるなら 35 に下げる
#define CURVE_SPD_TO 75         // 【基本いじらない】遠くのずれがこれ以上で、上限がいちばん低くなる(画面の端がだいたい 75〜80)
#define CURVE_SPD_HI 34.0f      // 【いじってよい】ゆるめのカーブの速さの上限
#define CURVE_SPD_LO 27.0f      // 【いじってよい】きついカーブ(R450 など)の速さの上限。安全版はこの S 字を 27〜31 で通って完走している。
                                //   23 秒台をねらって HI 41 → 43、LO 33 → 35(data0348 のカーブのずれの最大は 41〜64。戻すなら 41 / 33)
                                //   きついカーブで落ちるなら 1 ずつ下げる(30、29)。HI・LO とも SPD_TARGET_ENC より大きいと効かない
                                //   カーブを速くするため HI 37 → 39、LO 31 → 32 に上げた(data0333〜0338 のカーブのずれの最大は 39〜64 で、端の 75 まで余裕があった)
#define CURVE_CAP_DOWN 0.04f    // 【基本いじらない】上限を下げる速さ(1ms ごと。0.1 秒で 4)
#define CURVE_CAP_UP 0.005f     // 【基本いじらない】上限を戻す速さ(1ms ごと。0.1 秒で 0.5)。速く戻すとカーブの中でガタガタした(data0313)
#define SPD_CAP_BRAKE_MUL 1.5f  // 【基本いじらない】上限を超えたときのブレーキの強さ(下り坂のブレーキの何倍か)。4 だとガタガタした

// ---- ハンドル(舵) --------------------------------------------------
// 舵 = 手前のずれ × TRACE_P + 遠くのずれ × TRACE_FAR_K + ずれの動き × TRACE_D (速いほど手前を弱く、遠くと D を強くする)
#define TRACE_P 0.18f           // 【いじってよい】手前(23 行目)のずれに掛ける強さ。直線でふらふら揺れるなら 0.16、カーブで外へふくらむなら 0.20。
                                //   0.26 以上はクランクの手前で振れて、クランクを見つけられなかった(data0210, 0211)
#define TRACE_FAR_K 0.08f       // 【いじってよい】遠く(10 行目)のずれに掛ける強さ(先読み)。カーブの入口で遅れて外へふくらむなら 0.09〜0.10
#define TRACE_D 0.4f            // 【基本いじらない】ずれの動きに掛ける強さ(揺れ止め)
#define TRACE_BIG_FROM 30       // 【いじってよい】手前のずれがこれより大きいと、舵を足し始める(きついカーブで外へふくらみかけたとき)
#define TRACE_BIG_K 0.10f       // 【いじってよい】超えたずれ 1 につき足す舵。0 にすると前と同じ。ずれ 60 なら +3。
                                //   まだカーブで外へ出るなら 0.15、カーブの中でガタガタ揺れるなら 0.05
#define LOST_STEER 25           // 【基本いじらない】線が画面の端から消えたとき、消えた側へ切り続ける舵(クランクと同じ強さ。いちばん大きい切れ角)
#define CRANK_LOCK_MS 700       // 【基本いじらない】クランクのあと、手前の 1 行だけで線を追いかける時間(ms)。1200 だと右クランク後の S 字の入口でも
                                //   追いかけが続き、舵が半分しか切れずに落ちた(data0285, 0311, 0314)。短くしすぎると、出た直後に別の線をつかむ

//==================================================================//
// ★ ここまで ★  ここから下はいじらない(いじるときは相談してから)
//==================================================================//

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
    2772 // 2781 → 2772(半分戻す)。+1 度(2781)にしたら、直線で車がセンターラインの右に 1〜2cm 寄って走った(12/1 動画 412)。 2763 → 2781(+18 = 1 度右)。ハンドルのガタを直したら、真ん中で前輪が少し左を向くようになった(12/1。直線の線の位置の平均 -2.4 → +3)。 3070        // 1.5ms / 0.48us - 1 = 3124   最初３０５０
// 値を足すと右　減らすと左
// 3100
#define HANDLE_STEP 18 // 1 degree value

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

// 線の明るさのしきい値の自動調整
// 通常トレースで線の検出を始めるまでの待ち時間(ms)。クランク・レーンチェンジ直後の偽の線を避ける
#define LINE_DETECT_WAIT_MS 350
// 右クランクのあと 1.0 秒で、コースを外れかけて偽のハーフを読んだ(実車 data0171)。本物のハーフは 1.7 秒以上あと
#define LINE_DETECT_WAIT_RCRANK_MS 1200
// レーン復帰のあとは本物のイベントが 3 秒以上来ないので、誤検出を防ぐため長く待つ(実車 data0046: 右レーンの 1.3 秒後に偽のクロス)
#define LINE_DETECT_WAIT_LANE_MS 2500
// 左レーンのあと 7〜8 秒のカーブで、別の線を拾って偽のクロス・ハーフを読んだ(実車 data0154, 0156, 0166)。次の本物のクロスは 10 秒以上あと
#define LINE_DETECT_WAIT_LLANE_MS 8000
// 左クランクのあとも、1.2〜1.3 秒後に偽のクロスを読んだ(実車 data0105, 0118)。本物のハーフは 2.0 秒以上あと
#define LINE_DETECT_WAIT_LCRANK_MS 1500
// 片側だけ映った線の「行全体の明るい画素数」がこれ未満なら、ハーフではないので無視する
#define HALF_CURVE_DEV 41        // 直前 HALF_CURVE_FRAMES フレームのずれがこれ以上ならハーフを捨てる
#define HALF_CURVE_FRAMES 10     // 見るフレーム数(約 0.17 秒)。3 では、S 字の切り返しでずれが +60 → -31 と 0 を通ったところの偽ハーフ(data0397)を
                                 // 捨てられなかった。10 にすると、レーンチェンジした本物のハーフは最大 36、S 字の偽物 8 件は 45 以上。
                                 // 10 フレームで 41 以上になる本物は、クロスの最初のコマをハーフと読んだもの(data0280, 0386)だけで、次のコマでクロスとして読める
#define HALF_N_MIN 85
#define HALF_TO_CROSS_MS 36       // ハーフを読んでからこの時間(ms)以内に反対側が光ったらクロスに直す
#define HALF_SOFT_MS 60         // ハーフを読んでからこの時間(ms)は、ブレーキを HALF_SOFT_MOTOR までにする(クロスの読み直しを待つ間)
#define HALF_SOFT_MOTOR 0       // そのあいだの出力の下限(%)。0 = 逆転しない
#define FRAME_BAD_AVG 45        // 白く飛んだコマとみなす: 行の平均が地面の明るさよりこれ以上明るく、
#define FRAME_BAD_MAX 245       // 一番明るいところがこれ未満(線が白く光っていない)
#define HALF_TO_CROSS_N_MIN 95
#define HALF_TO_CROSS_OPP_MIN 26
// レーンチェンジ(53〜55)で検出の行・中心線の行・偏差の行を手前に下げる行数
#define LANE_ROW_DOWN 3 // 0 にすると右レーンが曲げすぎた(data0058, 0061)ので 3 に戻す
// レーンチェンジの旋回(55)で、センターラインが見えても復帰してよくなる最短時間(ms)
#define LANE_MIN_MS 95 // ハンドルのキープ時間。舵を大きくして短く曲げ、早く横へ出る(バーに触れないため)
// 旋回の最長の時間(ms)。キープ時間より長くする。長いと曲げすぎる
// 旋回の終わりはカメラの 1 コマ(約 16.7ms)ごとに見るので、境目の 135 だと 133ms で終わる回と 150ms で終わる回があった。
// 150ms の回は 2 割以上多く曲がって奥の結束バンドに近づいた(data0229)。境目から離して、右は必ず 133ms、左は必ず 150ms で終える
#define LANE_MAX_MS_RIGHT 125
#define LANE_MAX_MS_LEFT 142
// 右レーンは 53 で最低これだけ待ってから曲げ始める(ms)。切れ目を早く読むと曲げ始めが早すぎ、左の線を取った
// (実車 data0110, 0111, 0138: 84〜85ms で失敗。data0104, 0107, 0108, 0139: 102〜119ms で成功)
#define LANE_CUT_MIN_RIGHT 100
// 右レーンは 53 でこの時間(ms)がすぎたら、切れ目を読めなくても曲げ始める。読むのが遅い回は曲がり始めがばらついた(100〜134ms)
#define LANE_CUT_MAX_RIGHT 110
#define LANE_CUT_MAX_LEFT 90 // 舵を強くしたら(16.5)、入口の角で左前輪が目印に触れた(動画 1121_0928)
// 切れ目を遠くの行で読み、読んでから左右別の時間だけ待って曲げる(曲げ始めの場所を待ち時間で直接決める)
// 舵を強くした(右 -17.8 / 左 16.5)ので、近くの行で読んでからでは曲げ始めが遅く、出口の結束バンドに寄った(動画 DATA167)
#define LANE_CUT_ROW 22           // 53 で切れ目を読む中心線の行(小さいほど遠く)。以前は 28
#define LANE_TURN_DELAY_RIGHT 8   // 切れ目を読んでから右へ曲げ始めるまで(ms)。10 では出口の結束バンドに左前輪が近づき(DATA201)、0 では抜けたあと線が -64 まで振れて怖かった(data0204)。
                                  // 5 では曲げ始めに車のお尻が段差の内側の角の結束バンドに近づいた(動画 331, 332)ので 8 にした(10 の出口側の失敗は避ける)
#define LANE_TURN_DELAY_LEFT 20 // 切れ目を読んでから左へ曲げ始めるまで(ms)。10 では、入口の角の目印(手前)に左前が近づいた(動画 277)。0 では速くしたぶん切るのが早すぎた
#define LANE_CUT_GUARD_MS 45 // 53 に入ってすぐは切れ目を読まない(ms)。20 では左レーンで 17ms に早読みして曲げすぎた(data0170)。ふつうは 66〜84ms で読む
#define LANE_CUT_FALLBACK_RIGHT 90 // 切れ目を読めなくても、53 でこの時間がすぎたら曲げる(ms)
#define LANE_CUT_FALLBACK_LEFT 80
// 右レーンのハンドルの補正。曲げ始めの直前に線が右へ動いていると車は左を向いていて足りず(18〜22)、線がすでに左にあると曲げすぎる(-4〜-8)
// 右レーン 31 回の集計より。固定の値ではどちらかが失敗するので、走りごとに補正する
#define LANE_ROW_SCAN 60          // 線の位置を見る行
#define LANE_SLOPE_FROM 12        // 線の動きがこれより大きいとハンドルを増やす
#define LANE_SLOPE_GAIN 0.2f
#define LANE_SLOPE_MAX 0.0f  // 増やす補正は使わない(data0111, 0115: ハーフ中の舵で線が動き、誤って舵を増やして通り越した)
#define LANE_POS_FROM -2          // 線の位置がこれより左だとハンドルを減らす
#define LANE_POS_GAIN 0.2f
#define LANE_POS_MAX 1.5f
// 左レーンの補正。線が右に寄っていると車はもう左にいて、通り越す(きれい +1、通り越し +4.6。実車 data0037: +11)
#define LANE_LEFT_POS_OVER 3      // 線の位置がこれより右だとハンドルを減らす
#define LANE_LEFT_POS_UNDER -4    // 線の位置がこれより左だとハンドルを増やす
#define LANE_LEFT_POS_GAIN 0.2f
// レーン復帰の直後は舵のゲインを下げる。線を通り越したあとに大きく切り返して反対側へ落ちた(実車 data0043, 0044: 舵 16)
#define LANE_RECOVER_GAIN_MS 1200
#define LANE_RECOVER_GAIN 0.21f
// レーン復帰の直後に線が 2 本映ると、通常トレースはその時の車の位置しだいで違う線を追った(成功と失敗で入り方の値に差がなかった)
// 復帰後 LANE_LOCK_MS は 60 行目の線を見て、曲がった側の外から入ってきた線をつかみ、以後はいちばん近い線を追い続ける
#define LANE_LOCK_MS 1200
#define LANE_LOCK_FROM 30         // 曲がった側でこの画素より外の線をつかむ
#define LANE_LOCK_JUMP 50         // 1 フレームでこれより離れた線には乗り換えない
#define LANE_LOCK_GAIN 0.22f      // つかんだ線の位置で舵を決めるゲイン
// 右クランクの出口でも線をつかんで追う。曲がりすぎるとセンターラインが画面の左端へ逃げ、偏差は縁の線との中間を指して舵がほぼ 0 になり、レーンの間を走った(実車 data0132, 0135, 0147)
// レーンの旋回中、遠くの行で新しい線が曲がった側の端から入ってきたら、そこで旋回をやめる(線を早く見つけて曲がりすぎを防ぐ)
// 近くの行(60)では旋回が終わってから 0.1 秒後にしか見えず、そのあいだに曲がりすぎて線が画面を横切った(実車 data0178, 0180, 0181)
#define LANE_TURN_SCAN_ROW 32     // 旋回中に新しい線を探す行(小さいほど遠く)。40 では旋回中に線が一度も映らなかった(data0182)
#define LANE_TURN_SEEN 50         // この位置より曲がった側の端にある線を、新しい線とみなす
// レーン後に線を追う舵に、線の動き(1 フレーム)で早めに戻す項を足す。位置のゲイン 0.22 は変えない
// (以前は位置のゲインまで 0.16 に下げて戻す力が足りず落ちた: data0173, 0174)
// 位置だけだと線が画面を横切り切るまで反対へ切らず、端に張り付いてから逆へ大きく振れた(実車 data0187: +72 → -65 → +73)
#define LANE_LOCK_D 0.6f          // 1 フレームの線の動きに掛けるゲイン(レーン後)
#define LANE_LOCK_D_MAX 30        // 線の動きの上限(乗り換えたときの跳びを抑える)
#define LANE_LOCK_HANDLE_LIM 16   // レーン後に線を追うときの舵の上限。20 では右レーンのあと、画面の右端(+69)に入ってきた線へ舵 18 で切り、
                                  // 線が 80ms で真ん中を通り越して -20 で切り返し、ずれ 76〜79(画面の端)まで振られた(data0342)ので 16 にした
// 通常トレースに D(偏差の動きで早めに戻す)を足す。P(0.242)はそのまま。速くすると P だけでは戻しが遅れ、
// カーブの出口で振れて線を見失った(実車 data0199, 0200)。レーン後の追い方に D を足したら振れが減った(data0188)
// 遠くを見る項。近く(23 行目)だけだとカーブに入ってから舵を切るので、速くすると外へふくらんだ。遠くの偏差を足して早めに切る
#define TRACE_FAR_ROW 10 // 遠くの行(小さいほど遠く)。18 は手前の 23 行目とほぼ同じ値で先読みにならなかった。10 行目はカーブの入口で 1 コマ早く、23 行目の 1.5〜2 倍大きく動く(data0269)
// 速いほど遠くを強く、手前を弱く、D を強くする(下の TRACE_GAIN_SPAN など)。速さ 25 で今までどおり
// 速さ 25(今までの平均)で今までと同じ。速くなると、同じ時間で先のカーブに着くので、早めに切り始める
#define TRACE_FAR_SPD_REF 22.0f
                                  // 【絶対完走版】25 → 22。舵のゲインは速さで変わり(遅いほど手前のゲインが強い)、直線を 34 → 31 に下げたら
                                  // 手前のゲインが約 2 割強くなってふらついた(data0021: 直線の舵のばらつき 3.88、安定版 data0020 は 2.36)。
                                  // 速さの基準を 3 下げて、安定版と同じゲインで走らせる。揺れ止めも安定版と同じ 0.4 に戻す
#define TRACE_GAIN_SPAN 10.0f     // 速さ 25 からこれだけ速くなったら最大
#define TRACE_NEAR_CUT 0.5f      // 手前のゲインを最大でこの割合だけ下げる(0.18 → 0.09)
#define TRACE_FAR_ADD 0.5f      // 遠くのゲインを最大でこの割合だけ上げる(0.08 → 0.12)。速いときは全体を弱くする(速さ 33〜39 で ±35〜60 の揺れが続いた: data0255)
#define TRACE_D_ADD 0.75f      // D を最大でこの割合だけ上げる(0.4 → 0.7)
// カーブの減速も、手前の行と遠くの行の大きいほうで決める(カーブに入る前から少し落とす)
// 近くのゲイン。遠くの項を足したぶん下げて、合計(0.26)を元の 0.242 に近くする。0.242 + 0.10 では舵が強すぎ、
// クランクの手前で振れてクランクの線を見つけられなかった(data0210, 0211)
#define TRACE_D_MAX 9             // 偏差の動きの上限。15 では 23 行目の単発の跳び(線は動いていないのに 8→29)で舵が -10 蹴られ、左ハーフの手前で車がずれてクロスと読んだ(data0202)。ふだんの動きは 9 割が 5 以下
// カーブの曲がり具合(23 行目の偏差の大きさ)に合わせて出力の上限を下げる。場所や時間で決めた上限では、電池や速さで
// 同じカーブでも曲がり切れたり外れたりした(実車 data0199, 0200, 0208)。直線(偏差が小さい)では上限 92 のまま速く走る
// 上限 = CURVE_TOP - CURVE_K × |偏差|。偏差が増えたらすぐ下げ、減ったら CURVE_RELEASE ずつゆっくり戻す
#define CURVE_TOP 99.0f
#define CURVE_K 0.10f             // 0.4 では 1 周 2 秒遅くなり、正確さも変わらなかった(data0209)。極端に曲がったときだけ下げる。
                                  // data0346 はカーブの 57% でこの出力の上限に張り付き、エンコーダのカーブの上限(41/33)に届いたのは 11% だけだったので、
                                  // 0.15 → 0.10、下限 82 → 88 にした(速すぎるときはエンコーダのカーブの上限で止める)
                                  // data0347 でもカーブの 61% でこの上限に張り付いた(出力 89)ので、0.10 → 0.05、下限 88 → 92 にした
                                  // data0348(約 24.3 秒)でもカーブの 47% で張り付いたので、0.05 → 0.03、下限 92 → 96 にした
                                  // 0.03 / 96、速さの上限 43 / 35 では右クランク後の 2 つ目の S 字に落ちた(data0382, 0354)ので、24.3 秒の版(lv4t)の 0.05 / 92、41 / 33 に戻した
#define CURVE_MIN 82.0f
#define CURVE_RELEASE 0.03f       // 1ms に戻す出力(%)
// 通常トレース中もセンターラインを 1 本追い続け、線が 2 本映って真ん中に線がない(センターラインと縁の間に入り込んだ)ときは、
// 追っている線に向けて舵を切る。偏差は 2 本の真ん中を指して舵が 0 になり、ずれたまま走ってクロスやハーフを読み違えた
// (実車 data0218: 右レーン後のカーブでずれ、右クランク手前のクロスのあと左クランクと読んだ。ほかに data0186, 0190 など)
#define TRACE_TRACK_NEAR 30       // この範囲に線が 1 本だけあれば、それをセンターラインとして追い直す
#define TRACE_TRACK_JUMP 50       // 1 フレームでこれより離れた線には乗り換えない
#define TRACE_TRAP_GAIN 0.22f     // 入り込んだときに、追っている線へ切る舵のゲイン
// 入り込んだとみなすのは、偏差が小さい(舵がほとんど切れていない)のに、追っている線が遠いときだけ。
// カーブで縁が映っただけのときは、ふだんの追い方のほうが強く切れている(data0204, 0213, 0214 で偏差 50〜64)ので邪魔しない
#define TRACE_TRAP_DEV_MAX 30
#define TRACE_TRAP_FAR 40
// カーブの中(遠くのずれが TRACE_TRAP_CURVE_MAX 以上)では、入り込んだときの舵を使わない。
// 右クランク後の S 字の 2 つ目の曲がりで、手前の線が -54 に寄って縁(+60)と 2 本映り、入り込んだと判断して逆向き(左)へ切り、
// そのまま線を見失って落ちた(data0009 12/1: 遠くのずれ -50、偏差 -29 なのに舵が逆)。入り込みが起きるのは直線(レーンのあと)
#define TRACE_TRAP_CURVE_MAX 15
// クランクのあと線を追いかける時間。1200 だと右クランクのあとの S 字の入口(出口から約 1.05 秒)まで追いかけが続き、
// 手前の 1 行だけ見る追いかけの舵は先読みがないので、通常トレースの半分くらいしか切れず、速いと線が画面の外へ出て落ちた
// (data0285, 0311, 0314: 1.0〜1.2 秒の舵が式の 0.3〜0.4 倍、偏差 70。追いかけが効いていなかった 0307 の 1 回目は偏差 48 で通過)。
// 0.6〜0.8 秒では追いかけの舵と通常トレースの舵の差がほぼ 0〜2(data0285〜0315 の全クランク)なので、700 で切り替えてもガクッとしない
// 右レーンのあとの右クランクは、出口から左ハーフ(約 1.7 秒後)までまっすぐなので、ハーフまで線の追いかけを続ける。
// 1200ms で通常トレースに切り替えると、23 行目の偏差が 18〜28 に跳んだ回で舵がガクッと動き、左ハーフまで左右に揺れ続けた
// (data0229, 0230, 0231。0233 は揺れたままハーフを読み落として落ちた)。追いかけている間は舵 0〜-1 で安定していた。
// ほかのクランクは 1〜2 秒後に S 字があるので、今までどおり 1200ms
#define CRANK_LOCK_LONG_MS 2400
// 左クランクの出口でも線をつかむ。曲がったあと左端のセンターラインと右の縁が映り、偏差が中間を指して寄せきれず外へ落ちた(実車 data0164, 0165)
// 左クランクは右寄りすぎる線(縁)をつかまない
#define CRANK_LOCK_LEFT_MAX 45
#define LANE_LEFT_LESS_MAX 0.0f  // 減らす補正は使わない。線が右寄りのときに減らすと曲がる量が足りなかった(実車 data0076, 0088)
#define LANE_LEFT_MORE_MAX 0.0f  // 増やす補正は使わない。線が左にあるときに増やすと通り越した(実車 data0044)
// 右クランクのこの時間(ms)のあいだは、左レーンのハーフが少し欠けていても読む。左レーンは右クランクの約 2 秒後にある
// (実車 data0011: 左 18・右 0・行全体 82 で見逃した)。この時間の外で緩めると誤検出が増える
// HALF_LEFT_*: 右クランクのあとの左ハーフ用のゆるい判定(場所と時間で決めるコース専用の判定なので、いまは使っていない)
#define HALF_LEFT_FROM_MS 1500
#define HALF_LEFT_TO_MS 3000
#define HALF_LEFT_N_MIN 75
#define HALF_LEFT_L_MIN 16
#define HALF_LEFT_R_MAX 8
// レーンチェンジ(52・53)の舵のゲイン。手前の行(近く)を見ているので、通常より下げる
#define LANE_GAIN_52 0.25f
#define LANE_GAIN_53 0.15f
// 左クランクの時間(ms)
#define CRANK_LEFT_MS 400
// 走り始めの区間で来た左クランクは、速度が出ていなくて回り切れないので長くする(実車 data0083: 走り出して 4.8 秒で落ちた)
#define CRANK_LEFT_START_EXTRA_MS 50
// クランクの回し終わりをカメラで決める。400ms 決め打ちでは、入る速さや電池で曲がる量がばらつき、
// 回し終わりの新しい線の位置が +30〜+73(右クランク)と大きくばらついた(実車 data0130〜0176)
// 曲がった側の端から新しい線が入ってきて(右クランクなら +60 以上)、真ん中寄りまで来たら(+40 以下)回すのをやめる
#define CRANK_END_SEEN 50         // 新しい線が入ってきたとみなす位置(曲がった側の端)。60 では -57 から入ってきた線を見落とし、時間いっぱい回って曲がりすぎた(data0222)
#define CRANK_END_X 40            // ここまで来たら回すのをやめる位置
#define CRANK_END_FROM_MS 250     // 回し始めてからこの時間(ms)より前は見ない
#define CRANK_END_MIN_LEFT_MS 370 // 左クランクはこれより早くやめない。速く入ると 334ms でやめて曲がり足りず外へ落ちた(data0207)
#define CRANK_END_MIN_MS 330      // これより早くはやめない(ms)
#define CRANK_END_OUTER 30        // 左クランクの出口で、右側(外側)にもこの位置より外に線が映っていれば、向きがそろったとみなす
#define CRANK_END_ONE_LINE_LEFT_MS 420 // 線が 1 本しか映らないときは、この時間まで回す
// 左クランクで、新しい線が画面の真ん中(±CRANK_END_CENTER)まで来たら、外側の線が見えなくても回すのをやめてよい。
// 速く回った回は、線が 367ms で真ん中を通り過ぎたのに、外側の線が見えないので 420ms 以降まで回り続け、回りすぎて落ちた(data0326 の 2 周目)。
// data0270〜0326 の 172 回のクランクで、この条件で早く終わるのは 4 回だけ
#define CRANK_END_CENTER 12
// 左クランクで外へ落ちた 5 回(data0207, 0215, 0218, 0222, 0231)は、どれも出口で線が 1 本以下で、334〜467ms。
// 落ちなかった回は、ほぼすべて出口で線が 2 本(内側の線 約 -45、外側の線 約 +65)映っていた
// 左クランクで、決め打ちの時間になっても回し終わりが決まらず(内側から新しい線が入ってきたが、まだ真ん中まで来ていない)なら、
// 内側(-35 より左)と外側(CRANK_END_OUTER より右)の 2 本の線がそろって見えるまで、最大 CRANK_LEFT_MORE_MS だけ回し続ける。
// 完走した回は、決め打ちの時間で終わっても出口で 2 本見えていた(-51 と +60 など)。曲げ始めで車が右を向いていた回(曲げ始めの線の位置 -17〜-31、ふだんは -12〜+4)は、
// 467ms で回すのをやめて回り足りず、出口でも左へ切り続けて外へ寄った(data0246, 0257, 0260)
#define CRANK_LEFT_MORE_MS 80
#define CRANK_END_EXTEND_MS 60    // 線が来なくても、決め打ちの時間にこれだけ足したらやめる(ms)
// 右クランクの時間(ms)。入口の速度がほぼ 0 のときは回りが足りなかった(実車 data0030)
#define CRANK_RIGHT_MS 400
// クロスからクランクまで(p23)が短い = 速く入った。そのときは曲がりすぎて出口で外の線を拾った(実車 data0132, 0135: p23 184〜201ms)
#define CRANK_FAST_P23_MS 250
#define CRANK_RIGHT_FAST_MS 400
// 片側だけの判定でも、行全体の明るい画素数がこれ以上ならクロスとして扱う。本物のハーフは 107 以下(p52 の途中は 104 以下)
// クロスは 2 フレームに割れて片側ずつ映ることがある(実車 data0143: 左 12・右 29・107 のあと 左 29・右 26・116)
// 10 行手前の行が左右とも光ってもクロスにしないとき: 検出の行ではハーフがはっきり(行全体 HALF_N_MIN 以上、片側だけ HALF_LINE_MIN 以上)映り、
// 8 行で数えた行全体が CROSS_N8_MIN 未満。data0246 は右ハーフ(左 20・右 29、8 行で 110)を手前の行(左 22・右 28)だけでクロスと読み、落ちた。
// data0235〜0247 で 8 行の数は、本物のクロス 129〜157、ハーフ 99〜110
// 片側だけ光って行全体が CROSS_N_MIN 以上のときも、8 行の数が CROSS_N8_MIN 未満ならクロスにしない(data0262: 左ハーフが行全体 108・8 行で 111 で、クロスと読んだ)
#define CROSS_N8_MIN 120
#define CROSS_N_MIN 108
// 通常トレース(11)で、10 行手前の行の左右がどちらもこれ以上なら、クロスとして扱う。p52 では使わない
// (実車 data0104: 本物の左ハーフの次のフレームで手前の行が左右 29・28 になり、クロスに化けて左レーンが読めなかった)
// (実車 data0092: 右クランクのクロスが 左 29・右 17 に欠けて左レーンチェンジに化けたが、手前の行は左右とも 29 だった)
// クロスのフレームが画素数 0 に欠けることがある(実車 data0108: 次のフレームの手前の行が 左 29・右 23)。26 では拾えなかったので 22 にした
#define CROSS_NEAR_MIN 22
// 通常トレースの舵に微分は使わない。線が止まっていても偏差のノイズを増幅して舵が振れた(実車 data0124: 線はそのまま舵 -8→8→-5)
// 片側の画素数がこれ以上で行全体が HALF_N_MIN 以上なら、ハーフとして扱う。普通の判定は 28 以上で、1 画素足りないと見逃す
// (実車 data0124: 左レーンのハーフが 左 27・行全体 92 で見逃された)
#define HALF_LINE_MIN 23 // ハーフの光った側の下限。26 にしたら、左クランク後に車が振れて右ハーフが 24 しか光らず読めなかった(data0276。前にも data0140 で 22〜24)
#define HALF_DARK_MAX 20 // ハーフの反対側の上限。S 字で縁の線が映ったコマ(左 22・右 24: data0256)はこれで外す。本物のハーフの反対側は 3〜19
#define HALF_C_LIT_MIN 26 // 中心線基準でハーフとみなす光った側の下限
#define HALF_C_DARK_MAX 15 // 中心線基準でハーフとみなす反対側の上限
#define HALF_WEAK_N_MIN 60   // 行全体が HALF_N_MIN に届かなくても、これ以上で下の条件がそろえばハーフ(速くて 1 コマしか映らなかったとき)
#define HALF_WEAK_N8_MIN 80  // そのとき 8 行の数もこれ以上
#define HALF_WEAK2_N8_MIN 85 // 8 行の数がこれ以上なら、光った側が HALF_LINE_MIN でもハーフ(data0392 の左ハーフ: 8 行 91)
#define HALF8_N8_MIN 100     // 8 行の最大で数えたハーフ: 8 行の数がこれ以上(ふだんの直線は 35〜50、ハーフは 100〜110)
#define HALF8_LIT 27         // 光った側(中心線の片側、8 行の最大)の下限。片側の幅は 29
#define HALF8_DARK 15        // 反対側の上限(中心線の半分の幅が 6〜11 入る)
#define HALF8_CONFIRM_LIT 22 // ハーフと読むには、8 行の最大で中心線の光った側がこれ以上(本物は 27〜29、坂の上の偽物は 12)
#define HALF8B_N_MIN 50        // 8 行の数 85 から読むハーフ: 行全体の下限
#define HALF8B_N8_MIN 85       // 8 行の数の下限(ふつうの 8 行のハーフは 100)
#define HALF8B_DARK_MIN 4      // 反対側の下限(センターラインの半分が映っていること。0 ならコースから外れかけ)
#define HALF8B_DEV_MAX 30      // ずれの上限(直線で線を追えているとき)
#define HALF8C_N_MAX 60        // 8 行の帯にだけ映ったハーフ: 4 行の行全体がこれ未満のときだけ(クロスの映り始めは 70〜80)
#define SEED_ROW_UP 5          // 線を追う起点を決める行(画像の一番下から何行上か)
#define SEED_W_MIN 4           // 線とみなす幅の下限(画素)
#define SEED_W_MAX 40          // 線とみなす幅の上限(画素)。コースの縁や横線はこれより広い
#define SEED_MAX 45            // 起点を画面の中央からこれ以上は離さない(縁の線は ±55 より外)
#define HALF_WEAK_LIT 27     // 光った側の下限(はっきり光っている)
#define HALF_WEAK_DARK 3     // 反対側の上限(ほぼ真っ暗)
// 52 で手前の行の左右がどちらもこれ以上、かつ検出の行の画素数が下の値以上なら、クロスとして扱う
// (実車 data0123: 左クランクのクロスが 右だけ映って右ハーフ扱いになった。本物のハーフでは検出の行の画素数は 40 台)
#define CROSS_NEAR_P52_MIN 26
#define CROSS_NEAR_P52_N 70
// クロスのあと(23)のクランクの線は、片側の画素数がこれ以上あれば検出する。普通の判定は 28 以上で、1 画素足りないと見逃す
// (実車 data0107: 左クランクの線が 27 で見逃され、83ms 遅れて曲がり始めてコースの奥へ入った)
#define CRANK_LINE_MIN 26
// 23 でクランクの線が見つからないときに通常トレースへ戻す時間(ms)。本物は最長 384ms。エンコーダは当てにしない
#define CRANK_SEARCH_MAX_MS 800
// 23 で左クランクの線が欠けて映ったときの候補。右クランクも 1 フレーム前に同じ形で映るので、この時間待って右が出なければ左とする
// (実車 data0019: 左 22・右 0・行全体 84 で見逃し、83ms 遅れて曲がらなかった。data0089 などは次のフレームが右クランク)
#define CRANK_CAND_N_MIN 75
#define CRANK_CAND_L_MIN 18
#define CRANK_CAND_R_MAX 8
#define CRANK_CAND_WAIT_MS 20
#define CRANK_BASE_N_MAX 60    // 行全体がこれ未満のコマ(横線が映っていない)で、左右の光り方の基準を作る
#define CRANK_BOTH_DIFF 6      // 左右とも光ったとき、基準からの増え方がこれ以上ちがう側をクランクの向きにする
#define CRANK_CAND_RISE 6       // 左クランクの候補にするには、左が探し始めの基準からこれ以上増えていること
// 線の明るさの平均の下限(これ以下には下げない)
#define TH_ALPHA 0.05f      // 線・地面の明るさの移動平均の係数(1 フレームごと。時定数 約 0.3s)
#define TH_DARK_DROP 0.6f   // 最大輝度がこの倍率より急に下がったフレームは、平均を更新せず前の値を使う
#define TH_HOLD_MAX 40      // 上の状態がこのフレーム数(約 0.7s)続いたら、本当に暗くなったとみて追従する
#define TH_MIN_GAP 20       // しきい値は地面の明るさより最低でもこれだけ高くする

// 坂の速度制御(通常トレース pattern 11)。詳しくは pattern 11 のコメント
#define SPD_FAST_ALPHA 0.0025f  // 速い平均の係数(1ms ごと。時定数 約 400ms)
#define SPD_REF_ALPHA 0.00025f  // 遅い平均の係数(時定数 約 4s)
#define SPD_REF_INIT 8.0f       // 遅い平均の初期値(走り出しの目安)
#define SPD_REF_HANDLE_MAX 8    // 遅い平均を更新する・上り坂の加速をするのは、舵がこれ以下(ほぼ直線)のときだけ
#define SPD_REF_MIN_ENC 4       // 遅い平均は、停止中・極端に遅いとき(これ未満)は更新しない(停止が多い日に平地の目安が下がり続けないように)
#define SPD_VALID_ENC 20         // エンコーダはよく 0 や途中の値を読むので、これ以上を読んだときだけ目標と比べる
// 平地の速さの目安は、これ倍より速いサンプル(下り坂)ではほとんど更新しない(1/8 の速さ)。下り坂で目安が上がり、ブレーキが働かなくなっていた(data0084: 目安 9→15)
#define SPD_REF_LEARN_MAX 1.3f
#define SPD_RATE 0.01f           // 目標との差 1 につき、1ms に変える出力(%)
// 上り坂の加速。速さが平地の目安のこの倍率より遅いと、遅れた分だけ出力を足す。場所のブレーキの上限より優先する
#define SPD_UP_RATIO 0.45f
#define SPD_UP_GAIN 5.0f
#define SPD_UP_MAX 16
#define SPD_UP_HANDLE_MAX 4      // 舵がこれ以下(ほぼ直線)のときだけ足す。カーブで足すと曲がり切れず線を外した(実車 data0045: 出力 88)
#define SPD_UP_MOTOR_MAX 90      // 上り坂で足したあとの出力の上限(%)。88 にしたら、左レーン後の上りで 88 まで上げて坂の上で速すぎ、下りのカーブでふらついた(data0193, 0194)
#define SPD_UP_OVER_ZONE 4       // 場所のブレーキの区間では、その上限からこれだけまで足してよい
// 場所のブレーキ。エンコーダは下り坂でも 16〜17 で頭打ちになる走りがある(data0007)ので、イベントからの時間で出力を抑える
// 下りは左レーン復帰の 5〜6.5 秒後、落ちたカーブは右クランクの 5〜5.5 秒後(data0120〜0164 で 35 以上を読んだ場所)
#define ZONE_LANE_FROM_MS 4700
#define ZONE_LANE_TO_MS 6700
#define ZONE_LANE_MOTOR 92
// 左レーン後のカーブ(6.9〜9.3 秒)。出力 82 で入ると左右に揺れて落ちた(実車 data0125)
#define ZONE_LCURVE_TO_MS 9500
#define ZONE_LCURVE_MOTOR 90 // 72 では外へふくらんで落ちた(data0160)
#define ZONE_CRANK_FROM_MS 0 // 右クランクを出てすぐ出力 68 に。0.5 秒まで 82 だと、出口すぐの左カーブ(0.5〜0.8 秒)を曲がり切れず落ちた(data0171)
#define ZONE_CRANK_TO_MS 7500
#define ZONE_CRANK_MOTOR 88 // 右クランク後 2.6〜7.5 秒(2 つ目の S 字)。94 では電池が元気なとき速さ 38〜41 で入って線を見失った(data0263, 0264。完走した 0260・0261 は 36〜38)
// 右クランクを出て 2.6 秒までの S カーブ(1.2 秒から左、続けて右)は 72 にする。76 では大きく振られ、
// センターラインと縁が 1 本ずつ映って舵が 0 になり外へ出た(実車 data0190)。完走した回(data0191)も振れは大きかった
#define ZONE_CRANK_EARLY_TO_MS 2600
#define ZONE_CRANK_EARLY_MOTOR 88
// レーンチェンジ復帰の直後は線を取り直す間だけ遅くする。出力 80 のままだと舵が振れた(data0016)
#define ZONE_RECOVER_MS 1500
#define ZONE_RECOVER_MOTOR 86
// 右レーンを抜けて 1.5〜3.2 秒の S カーブ。出力 82 で大きく振られ、センターラインとコースの縁が 1 本ずつ映って
// 偏差が真ん中(0)を指し、舵 0 のまま外へ出た(実車 data0186)
#define ZONE_RLANE_CURVE_TO_MS 3200
#define ZONE_RLANE_CURVE_MOTOR 92
// 左レーンを抜けて 1.5〜4.7 秒の上り坂。速さの制御が上りでエンコーダが遅いと読んで出力を上限 88 まで上げ、
// 坂の上で速すぎて下りのカーブでふらついて落ちた(実車 data0194, 0196)。上限を 88 にする前の 82 に抑える
#define ZONE_LLANE_CLIMB_MOTOR 95 // 上り坂の加速が区間の上限に +4 まで足すので、実際は 82 まで
#define ZONE_START_MOTOR 85     // 走り始めから最初のイベントまでの出力の上限。下りの場所がイベントから分からないので全部抑える(data0014)
// 左クランクのあとも、出た直後は出力を抑える。80 に戻って傾いたまま加速し、外へ落ちた(実車 data0086)
#define ZONE_LCRANK_MS 1000
#define ZONE_LCRANK_MOTOR 84
// 走り始めの区間の右レーンは遅いので、同じ時間でも曲がりすぎる。ハンドルをさらに減らす(実車 data0087)
#define LANE_RIGHT_START_LESS 1.0f
#define ZONE_SLEW 0.1f           // 1ms に変える出力(%)
// 最終の出力を下げるブレーキ。spdMotor を下げても、場所の上限より下には効かなかった(data0021: 31〜34 を読んでも出力 67 のまま線を外した)
#define ZONE_BRAKE_RATE 0.15f     // 1ms に下げる出力(%)
#define ZONE_BRAKE_MIN 50.0f     // 出力の下限(%)
#define SPD_BRAKE_RATE 0.03f     // 超えた 1 につき、1ms に下げる出力(%)
// クランクの手前(クロスを読んでから曲げ始めるまで)は、エンコーダを見て、決まった速さになるよう少しブレーキをかける。
// 速さがそろえば、曲げ始めのタイミングは同じでよく、ほかの場所を速くしてもクランクは変わらない。
// 上限を +3 したら曲げ始めの速さが 24〜26 → 29〜30 に上がり、曲がり始めが奥になって外へ落ちた(data0236, 0237)
#define CRANK_DETECT_ROW 21 // クランクを探す行(小さいほど遠く、早く曲げ始める)。22 でも左右のクランクで少し外の白線へ寄った(動画 274)
#define CRANK_APPROACH_K 7       // 目標より 1 速いごとに出力をこれだけ下げる
#define CRANK_APPROACH_MIN -40    // 下げる下限(マイナスは逆転のブレーキ)
// レーンチェンジの手前(ハーフを読んでから曲げ始めるまで)も、決まった速さにそろえる。旋回は決まった時間(右 133ms・左 150ms)なので、
// 入る速さがそろえば毎回同じだけ寄る。以前はハーフ直前の出力でブレーキの長さを決めていたが、出力と速さは場所でずれる
// エンコーダが壊れかけたとき(走っているのに 0〜3 ばかり読む)は、速さを使う処理が働かない。
// data0252, 0253 は 86〜87% のコマで 0〜3 になり、クランク手前のブレーキも速すぎるときのブレーキも効かず、S 字で落ち、左クランクで回りすぎた。
// 出力 50 以上で走っているのに 0〜3 を読む割合(移動平均)が ENC_BAD_RATE を超えたら「壊れた」とみなし、
// 出力の上限を ENC_BAD_MOTOR_MAX に下げ、クランク・レーンチェンジの手前は決まった出力(ブレーキなし)にする
#define ENC_BAD_ALPHA 0.05f       // 1 コマごとの移動平均の係数(約 20 コマ = 0.3 秒)
#define ENC_BAD_RATE 0.4f
#define ENC_BAD_MOTOR_MAX 76
#define LOST_FROM 45              // 偏差がこれ以上のあとに線が消えたら、消えた側へ切り続ける
#define LOST_MS 350               // 最長の時間(ms。通常トレースは 1ms ごとに動く)
// カーブのきつさで決める速さの上限(上の説明)。完走した速い走り(data0274, 0285)で、遠くのずれ 50〜70 のときの速さは平均 33〜34、
// 右クランク後の S 字はずれ 70 以上のまま速さ 33〜36 で入って外へ出た(data0294〜0297)
#define ENC_VALID_MIN 4          // エンコーダがこれ未満を読んだら数え損ねとみなす
#define ENC_HOLD_MS 500          // 数え損ねのとき、直前の値を使い続ける最長の時間(ms。これより長く 0 なら本当に止まったとみる)
// エンコーダの値に掛ける倍率。エンコーダの輪ゴムを新しくしたら多めに数えるようになった(同じ区間で 15,100 カウント)。
// この版で 24.17 秒を出したとき(data0351、前の輪ゴム)は 12,700、24.3 秒の data0348 は 14,100 だった。
// その間の 13,300 くらいの数え方にそろえるため 13,300 ÷ 15,100 = 0.88。小さくすると速く(0.84 で data0351 と同じ)、大きくすると遅くなる。
// 輪ゴムを替えたら、同じ区間のカウント数を測って合わせ直す
// 0.88 では直線が速すぎてクロスに速さ 41 で入り、ブレーキで前のめりになってカメラに線が映らず、右クランクを曲がりきれなかった(data0373)。
// 24.3 秒で安定していた data0348 と同じ数え方(14,100 ÷ 15,100)の 0.93 にした
#define ENC_SCALE 0.93f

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
int crankApproachMotor(int base, int target); // クランク・レーンチェンジの手前で、速さをそろえるための出力
void motor(int accele_l, int accele_r);
void handle(int angle);
void handleFine(float angle);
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
volatile float spdMotor = 74.0f; // 速さの制御の出力(%)
volatile float zoneMotor = 100.0f; // 場所のブレーキの出力の上限(%)
volatile int zoneKind = 3;         // 0: なし、1: 右クランクのあと、2: 左レーンのあと、3: 走り始め、4: 右レーンのあと、5: 左クランクのあと
volatile int crankRightMs = CRANK_RIGHT_MS; // 今回の右クランクの旋回時間(ms)
volatile float spdFast = SPD_REF_INIT, spdRef = SPD_REF_INIT;      // 坂の速度制御の移動平均(速い平均・遅い平均)
volatile int logSpdAdj = 0, logSpdFast = 0, logSpdRef = 0; // ログ専用
// 線の明るさのしきい値の自動調整(createLineFlag)。詳しくは createLineFlag のコメント
volatile bool thInit = false, thHold = false;
volatile float trackMax = 255, trackLo = 120;
volatile int thHoldCnt = 0;
volatile int logThreshold = 0;
volatile bool frameBad = false; // カメラの映像が白く飛んだコマ(クランクの判定に使わない)
volatile int logLeftCount8 = 0, logRightCount8 = 0; // 8 行の最大で数えた中心線の左右(ハーフの判定に使う)
volatile int logLineRef = 0, logLeftCountC = 0, logRightCountC = 0, logBrightTotal8 = 0; // 新しい数え方(ログだけ)
volatile int lineRefX = 0; // ハーフを数える行で追っている中心線の位置
volatile int logLeftCount = 0, logRightCount = 0, logBrightTotal = 0; // ログ専用(検出に使った左右の明るい画素数、行全体の明るい画素数)
volatile int logLeftCount2 = 0, logRightCount2 = 0; // ログ専用: 10 行手前の行の左右の明るい画素数(縦の帯か横の線かの見分け用)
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
volatile int crankForce = 0;  // クランクの向きを基準から決めたとき(1: 右、-1: 左、0: いつもの判定)
volatile bool crankWait = false; // 左右とも光って差がはっきりしないので、次のコマを待つ
volatile float crankBaseL = -1.0f, crankBaseR = 0.0f; // クランクを探しているあいだの、左右の光り方の基準
volatile int devAbsPrev3 = 0;               // 直前 HALF_CURVE_FRAMES フレームの deviationMedian23 の大きさの最大(カーブ中の偽ハーフを捨てる)
volatile signed int deviationMedian23 = 0; // 通常トレースの舵に使う、23 行目の偏差の直近 3 フレームの中央値
volatile float curveCap = 92.0f;   // カーブの曲がり具合で決めた出力の上限
volatile signed int deviationMedianFar = 0; // 遠くの行(TRACE_FAR_ROW)の偏差の直近 3 フレームの中央値
volatile float nearScale = 1.0f, dScale = 1.0f; // 速さに合わせた手前・D のゲインの倍率
volatile float encBadRate = 0.0f; // エンコーダが 0〜3 を読む割合(移動平均)
volatile bool encBad = false;      // エンコーダが壊れたとみなしたら true
volatile float farScale = 1.0f; // 速さに合わせた遠くのゲインの倍率
volatile signed int deviationD23 = 0; // 23 行目の偏差の 1 フレームの動き(通常トレースの D に使う)
volatile bool laneTurnSeen = false; // 旋回中に遠くの行で新しい線を見つけた
volatile bool laneLost = false; // レーンチェンジ中、手前の行のセンターラインがいったん切れたら true
volatile int laneCutMin = 0; // 53 で曲げ始めるまでの最低の待ち時間(ms)
volatile int laneLockX = 0;       // 復帰後に追っている線の位置(画像の中心から、右が正)
volatile int laneLockD = 0;        // 追っている線の 1 フレームの動き(右が正)
volatile int traceTrackX = 0;      // 通常トレース中に追っているセンターラインの位置(60 行目、右が正)
volatile bool traceTrackValid = false;
volatile bool traceTrap = false;   // 線が 2 本映って真ん中に線がない
volatile bool laneLocked = false; // 線をつかんだら true
volatile int crankLeftMs = CRANK_LEFT_MS; // 今回の左クランクの時間(ms)
volatile int crankTrackX = 0;        // クランク中に追っている新しい線の位置
volatile bool crankTrackValid = false;
volatile bool crankBothSeen = false; // 左クランクで、内側と外側の 2 本の線がそろって見えている
volatile int crankLockMs = CRANK_LOCK_MS; // 今回のクランクのあと、線を追いかける時間(ms)
volatile bool crankNewSeen = false;  // クランク中に新しい線が曲がった側の端から入ってきた
volatile bool crankEndReady = false; // 新しい線が真ん中寄りまで来た(回すのをやめてよい)
volatile float laneTurnHandle = 0.0f; // 実際に切る舵(補正後)
volatile int lanePos[4] = {0, 0, 0, 0}; // 52・53 の線の位置(新しい順。画像の中心から、右が正)
volatile int crankCandTime = -1; // 23 で左クランクの候補を見つけた時刻(cnt1)。-1 はなし
volatile int laneCutMax = LANE_CUT_MAX_LEFT; // 53 で曲げ始めるまでの最長の待ち時間(ms)
volatile int laneTurnDelay = LANE_TURN_DELAY_LEFT; // 切れ目を読んでから曲げるまで(ms)
volatile int laneCutSeen = -1; // 53 で切れ目を読んだ時刻(ms)。-1 は未読
volatile int laneMaxMs = LANE_MAX_MS_LEFT; // 55 の旋回の最長の時間(ms)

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
volatile float laneHandleVal;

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

    // int senn(int linegyou)関数内で直接取得
    // ログ取得用(生データ)
    signed int imageData0[160]; // 白線検出時に使用する生データ
    // 以下は列の位置を変えないよう、画像データのあとに足したログ(列 173 以降)
    signed int spdAdj;  // 坂の速度制御で足した出力(%。負は下り坂の減速)
    signed int spdFast; // 速い平均(10 倍)
    signed int spdRef;  // 遅い平均(10 倍)= 平地の速さの目安
    signed int thr;     // 線の明るさのしきい値(実際に使った値)
    signed int thMax;   // 線の明るさの移動平均
    signed int thLo;    // 地面の明るさの移動平均
    signed int thHoldF; // 急に暗くなったとして前の値を使ったフレームなら 1
    signed int cntL;    // 検出に使った左側の明るい画素数
    signed int cntR;    // 検出に使った右側の明るい画素数
    signed int brightN; // 行全体で明るい画素数
    signed int cntL2;   // 10 行手前の行で、左側の明るい画素数
    signed int cntR2;   // 10 行手前の行で、右側の明るい画素数
    signed int dev23;   // 舵に使う 23 行目の偏差(中央値)
    signed int zone;    // 場所のブレーキの種類
    signed int laneH;   // レーンの補正後の舵(10 倍)
    // ここから下は、ハーフ・クロスの新しい数え方を試すためのログ(判定にはまだ使っていない)
    signed int lineRef; // ハーフを数える行で追っている中心線の位置(画像の中心から、右が正)
    signed int cntLc;   // 中心線の位置を基準にした左側の明るい画素数
    signed int cntRc;   // 中心線の位置を基準にした右側の明るい画素数
    signed int dev10;   // 10 行目(遠く)の偏差。カーブを先に見つけられるか確かめる用
    signed int dev14;   // 14 行目の偏差
    signed int brightN8; // 8 行ぶん(斜めに映っても拾える)で、行全体の明るい画素数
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
            // 【修正③】ファイルが開けないときはマゼンタ点滅で止める
            if ((fp = fopen(moji_work, "w")) == NULL)
            {
                while (true)
                {
                    led_m(50, 1, 0, 1);
                }
            }
            fprintf(fp, "Log %d\n", i);

            for (unsigned int i = 0; i < log_no; i++)
            {
                // 【修正④】最後に "," を追加（totalとimageData0[0]がくっつかないように）
                fprintf(fp, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,",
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
                        log_data[i].total);

                // ログ取得用(生データ)
                // for (int u = 0; u < 3; u++)
                // {
                for (int t = 0; t < 160; t++)
                {
                    fprintf(fp, "%d,", log_data[i].imageData0[t]);
                }
                fprintf(fp, "%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,", log_data[i].spdAdj, log_data[i].spdFast, log_data[i].spdRef,
                        log_data[i].thr, log_data[i].thMax, log_data[i].thLo, log_data[i].thHoldF,
                        log_data[i].cntL, log_data[i].cntR, log_data[i].brightN, log_data[i].cntL2, log_data[i].cntR2, log_data[i].dev23, log_data[i].zone, log_data[i].laneH);
                fprintf(fp, "%d,%d,%d,%d,", log_data[i].lineRef, log_data[i].cntLc, log_data[i].cntRc, log_data[i].brightN8);
                fprintf(fp, "%d,%d,", log_data[i].dev10, log_data[i].dev14);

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
            fclose(fp); // fcloseしないと保存されない
            while (true)
            {
                led_m(50, 0, 0, 1); // スタートバーセットOK状態→緑色点灯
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
//------------------------------------------------------------------//
// 通常トレース(pattern 11)の中身。case 11 が長くなったので 3 つに分けた
//   traceCheckMarks : クロス・ハーフの判定
//   traceSpeed      : 速さ(アクセル・ブレーキ・カーブの減速)
//   traceSteer      : 舵
// 1ms ごとに case 11 から呼ばれる。中身は分ける前と同じ
//------------------------------------------------------------------//
// クロス・ハーフの判定。見つけたら pattern を 21(クロス)か 51(ハーフ)にする
void traceCheckMarks(void)
{
    // 検出を始めるまでの待ち時間。900ms だと、レーンチェンジの 450ms 後に来た右クランクのクロスを見逃した
    // (実車 data0066)。待ち時間の直後 300〜900ms に偽の線は出ていなかったので、LINE_DETECT_WAIT_MS に短くした
    if (cnt1 > ((zoneKind == 2) ? LINE_DETECT_WAIT_LLANE_MS : (zoneKind == 4) ? LINE_DETECT_WAIT_LANE_MS : ((zoneKind == 5) ? LINE_DETECT_WAIT_LCRANK_MS : (zoneKind == 1) ? LINE_DETECT_WAIT_RCRANK_MS : LINE_DETECT_WAIT_MS)))
    {
        if (!lineflag_cross && (((lineflag_left || lineflag_right) && logBrightTotal >= CROSS_N_MIN && logBrightTotal8 >= CROSS_N8_MIN) ||
                                (logLeftCount2 >= CROSS_NEAR_MIN && logRightCount2 >= CROSS_NEAR_MIN &&
                                 !(logBrightTotal >= HALF_N_MIN && logBrightTotal8 < CROSS_N8_MIN && ((logLeftCount < HALF_LINE_MIN) != (logRightCount < HALF_LINE_MIN))))))
        {
            lineflag_cross = true;
            lineflag_left = false;
            lineflag_right = false;
        }
        // 片側だけの反応で行全体が HALF_N_MIN 未満のものは、ハーフでもクロスでもない。中心線 1 本が判定の窓を埋めただけ
        // (坂の上など。実車 data0121: 左 28・右 0・行全体 45)。data0076〜0122 の 18 件はすべて誤検出で、本物のハーフは 87 以上だった
        if (!lineflag_cross && (lineflag_left != lineflag_right) && logBrightTotal < HALF_N_MIN)
        {
            lineflag_left = false;
            lineflag_right = false;
        }
        // 左右とも光ってクロスに見えても、8 行の数がクロスより少なく、中心線を基準に数えると片側だけなら、ハーフにする。
        // data0275: 走り出しで車が右にずれ(偏差 -26)、画面の中央で数えると左右とも 29 でクロスと読んだ。中心線基準では左 29・右 4
        if (lineflag_cross && logBrightTotal8 < CROSS_N8_MIN)
        {
            if (logLeftCountC >= HALF_C_LIT_MIN && logRightCountC <= HALF_C_DARK_MAX)
            {
                lineflag_cross = false;
                lineflag_left = true;
                lineflag_right = false;
            }
            else if (logRightCountC >= HALF_C_LIT_MIN && logLeftCountC <= HALF_C_DARK_MAX)
            {
                lineflag_cross = false;
                lineflag_left = false;
                lineflag_right = true;
            }
        }
        // ハーフ: 光った側が HALF_LINE_MIN 以上、反対側が HALF_DARK_MAX 以下
        if (!lineflag_cross && !lineflag_left && !lineflag_right && logBrightTotal >= HALF_N_MIN)
        {
            if (logLeftCount >= HALF_LINE_MIN && logRightCount <= HALF_DARK_MAX)
            {
                lineflag_left = true;
            }
            else if (logRightCount >= HALF_LINE_MIN && logLeftCount <= HALF_DARK_MAX)
            {
                lineflag_right = true;
            }
        }
        // 速いとハーフが 4 行にかかるのが 1 コマだけになり、行全体の数が HALF_N_MIN に届かないことがある(data0340: 行全体 68・左 28・右 0)。
        // 8 行の数も多く、片側だけがはっきり光っていて(画面の中央基準でも中心線基準でも)反対側がほぼ真っ暗なら、ハーフとみなす。
        // data0260〜0340 で、この条件に当てはまったのは data0340 の読み損ねた 1 コマだけ
        if (!lineflag_cross && !lineflag_left && !lineflag_right && logBrightTotal >= HALF_WEAK_N_MIN && logBrightTotal8 >= HALF_WEAK_N8_MIN)
        {
            if (logLeftCount >= HALF_WEAK_LIT && logRightCount <= HALF_WEAK_DARK && logLeftCountC >= HALF_C_LIT_MIN && logRightCountC <= HALF_C_DARK_MAX)
                lineflag_left = true;
            else if (logRightCount >= HALF_WEAK_LIT && logLeftCount <= HALF_WEAK_DARK && logRightCountC >= HALF_C_LIT_MIN && logLeftCountC <= HALF_C_DARK_MAX)
                lineflag_right = true;
        }
        // 8 行の数がもう少し多ければ、光った側が HALF_LINE_MIN(23)でもハーフとみなす。
        // data0392: 右クランク後の左ハーフが速さ 39 で 1 コマだけ(行全体 74・8 行 91・左 24・右 0・中心線基準 左 29・右 11)映り、読まずに落ちた。
        // data0260〜0392 でこの条件に当たったのは、読み損ねた本物の左ハーフ 2 コマ(data0340, 0392)だけ
        if (!lineflag_cross && !lineflag_left && !lineflag_right && logBrightTotal >= HALF_WEAK_N_MIN && logBrightTotal8 >= HALF_WEAK2_N8_MIN)
        {
            if (logLeftCount >= HALF_LINE_MIN && logRightCount <= HALF_WEAK_DARK && logLeftCountC >= HALF_C_LIT_MIN && logRightCountC <= HALF_C_DARK_MAX)
                lineflag_left = true;
            else if (logRightCount >= HALF_LINE_MIN && logLeftCount <= HALF_WEAK_DARK && logRightCountC >= HALF_C_LIT_MIN && logLeftCountC <= HALF_C_DARK_MAX)
                lineflag_right = true;
        }
        // 8 行の最大で中心線の左右を数えて、片側だけが埋まっていればハーフ。
        // data0398: 右クランク後の左ハーフ(速さ 38)が 2 コマとも 4 行の帯に半分しかかからず(左 13 → 21・右 10 → 12)、8 行の数は 105・107 あったのに読めずに落ちた
        if (!lineflag_cross && !lineflag_left && !lineflag_right && logBrightTotal >= HALF_WEAK_N_MIN && logBrightTotal8 >= HALF8_N8_MIN)
        {
            if (logLeftCount8 >= HALF8_LIT && logRightCount8 <= HALF8_DARK)
                lineflag_left = true;
            else if (logRightCount8 >= HALF8_LIT && logLeftCount8 <= HALF8_DARK)
                lineflag_right = true;
        }
        // 速くてハーフが 2 コマしか映らず、8 行の数が 87〜89 で上の 100 に届かずに読めなかった(data0025 12/1: 速さ 37、8 行の左右 29/9、中心線基準 29/8。data0022 も)。
        // 8 行でも中心線基準でも片側だけ埋まり、反対側にはセンターラインの半分(4〜15)だけが映っていて、線を追えている(ずれ 2〜30)ときは、8 行の数 85 からハーフにする。
        // data0399〜0025 で当たったのは、読み損ねたこの 3 コマだけ
        if (!lineflag_cross && !lineflag_left && !lineflag_right && logBrightTotal >= HALF8B_N_MIN && logBrightTotal8 >= HALF8B_N8_MIN &&
            abs(deviationMedian23) >= 2 && abs(deviationMedian23) <= HALF8B_DEV_MAX)
        {
            if (logLeftCount8 >= HALF8_LIT && logRightCount8 >= HALF8B_DARK_MIN && logRightCount8 <= HALF8_DARK &&
                logLeftCountC >= HALF_C_LIT_MIN && logRightCountC >= HALF8B_DARK_MIN && logRightCountC <= HALF_C_DARK_MAX)
                lineflag_left = true;
            else if (logRightCount8 >= HALF8_LIT && logLeftCount8 >= HALF8B_DARK_MIN && logLeftCount8 <= HALF8_DARK &&
                     logRightCountC >= HALF_C_LIT_MIN && logLeftCountC >= HALF8B_DARK_MIN && logLeftCountC <= HALF_C_DARK_MAX)
                lineflag_right = true;
        }
        // ハーフが 4 行の帯にはほとんどかからず、8 行の帯にだけ映ったコマ(行全体 37〜53)。8 行で片側だけ埋まり、反対側にセンターラインの半分が映り、
        // 線を追えていれば、ハーフにする。data0028 12/1: 右レーン後の右クランクのあとの左ハーフ(速さ 36)が、8 行で左 29・右 10 なのに
        // 4 行では左 18・行全体 37 しかなく、読めずに落ちた。行全体 60 以上は、クランク手前のクロスが右から映り始めたコマ(行全体 70〜80)と区別がつかないので使わない。
        // data0399〜0028 で当たったのは、本物のハーフ 7 コマだけ(うち 2 つが読み損ね)
        if (!lineflag_cross && !lineflag_left && !lineflag_right && logBrightTotal < HALF8C_N_MAX && logBrightTotal8 >= HALF8B_N8_MIN &&
            abs(deviationMedian23) >= 2 && abs(deviationMedian23) <= HALF8B_DEV_MAX)
        {
            if (logLeftCount8 >= HALF8_LIT && logRightCount8 >= HALF8B_DARK_MIN && logRightCount8 <= HALF8_DARK)
                lineflag_left = true;
            else if (logRightCount8 >= HALF8_LIT && logLeftCount8 >= HALF8B_DARK_MIN && logLeftCount8 <= HALF8_DARK)
                lineflag_right = true;
        }
        // 8 行で数えた行全体がクロスと同じくらい多ければ、片側だけ光って見えてもクロスにする。
        // data0255 は右クランク手前のクロスを右ハーフ(左 3・右 29、8 行で 156)と読み、レーンチェンジして落ちた
        if (!lineflag_cross && (lineflag_left || lineflag_right) && logBrightTotal8 >= CROSS_N8_MIN)
        {
            lineflag_cross = true;
            lineflag_left = false;
            lineflag_right = false;
        }
        // カーブで大きくずれている最中のハーフは捨てる。本物のハーフは直線にあり、直前 3 フレームのずれは最大でも 39(data0309)。
        // 右クランク後の S 字で、となりのコースの線が映ってハーフと読み、レーンチェンジして落ちた 5 件(data0266, 0297, 0302, 0381, 0390)は
        // どれも 43 以上だった
        if (!lineflag_cross && (lineflag_left || lineflag_right) && devAbsPrev3 >= HALF_CURVE_DEV)
        {
            lineflag_left = false;
            lineflag_right = false;
        }
        // ハーフの最後の確認: 8 行の最大で中心線の光った側が埋まっていなければ、ハーフにしない。
        // data0410: 坂の上で、車が線から右へずれ(中心線が左の窓に入って左 16〜21)、右の奥にコースの縁が映って行全体が 98 になり、
        // 左 24・右 0 で左ハーフと読んでレーンチェンジして落ちた。8 行の左右は 12/13 で、本物のハーフ(data0399〜0406 の 13 件)は光った側が 27〜29
        if (!lineflag_cross && lineflag_left && logLeftCount8 < HALF8_CONFIRM_LIT)
            lineflag_left = false;
        if (!lineflag_cross && lineflag_right && logRightCount8 < HALF8_CONFIRM_LIT)
            lineflag_right = false;
        if (lineflag_cross)
        {
            encoder.clear();
            pattern = 21;
        }

        else if (lineflag_right)
        {
            encoder.clear();
            pattern = 51;
            laneStraightMotorPower = 80;
            laneDistance = 125;

            laneCutMin = LANE_CUT_MIN_RIGHT;
            laneCutMax = LANE_CUT_FALLBACK_RIGHT;
            laneTurnDelay = LANE_TURN_DELAY_RIGHT;
            laneMaxMs = LANE_MAX_MS_RIGHT;
            // 強く曲げて短く切る(舵・内側モータとも強め、旋回 125ms)。以前: -11.9 / 75・62 / 160ms
            laneHandleVal = -17.8f;
            laneMotorPowerLeft = 85;
            laneMotorPowerRight = 40;
            laneCounterMotorPowerRight = 40; // 旋回(55)で実際に使う右モータ。以前は未設定で常に 0 だった
        }
        else if (lineflag_left)
        {
            encoder.clear();
            pattern = 51;
            laneStraightMotorPower = 80;
            laneDistance = 140;

            laneCutMin = 0;
            laneCutMax = LANE_CUT_FALLBACK_LEFT;
            laneTurnDelay = LANE_TURN_DELAY_LEFT;
            laneMaxMs = LANE_MAX_MS_LEFT;
            // 強く曲げて短く切る(旋回 130ms)。以前: 11.5 / 60・70 / 165ms
            laneHandleVal = 16.5f;
            laneMotorPowerLeft = 40;
            laneMotorPowerRight = 85;
            laneCounterMotorPowerRight = 85; // 旋回(55)で実際に使う右モータ(以前は 0 だった)
        }
    }
}

// 速さを決める。結果は motorSpeed に入る
void traceSpeed(void)
{
    motorAcsel = 74;  // ログの基準の出力
    // 速さの制御。目標より遅ければ出力を上げ、速ければ下げる。
    // エンコーダは走っていても 0 を読むことがあるので、SPD_VALID_ENC 以上を読んだときの値だけ使う
    {
        // エンコーダが 0〜3 を読んだコマは数え損ねとみなし、直前のまともな値を使う(最長 ENC_HOLD_MS)。
        // 0 をそのまま使うと、遅い(上り坂)と思って出力を足し、下り坂のブレーキもかからず、速いまま S 字に入って落ちた
        // (data0235: 走行中の 44% のコマで 0〜3。下り坂の出力が 50 → 79〜81)。data0229 は 0%、0231 は 9%、0234 は 68% と増えている
        float encRaw = (float)encoder.getCnt();
        static float encGood = 0.0f;
        static int encBadMs = 0;
        float encNow = encRaw * ENC_SCALE; // 新しい輪ゴムの数え方を、24 秒台で走ったときの数え方にそろえる
        if (encRaw >= ENC_VALID_MIN)
        {
            encGood = encRaw * ENC_SCALE;
            encBadMs = 0;
        }
        else if (encBadMs < ENC_HOLD_MS)
        {
            encBadMs++;
            encNow = encGood;
        }
        spdFast += (encNow - spdFast) * SPD_FAST_ALPHA;
        if (abs(msd_handle) <= SPD_REF_HANDLE_MAX && encNow >= SPD_REF_MIN_ENC)
        {
            float refAlpha = (encNow <= spdRef * SPD_REF_LEARN_MAX) ? SPD_REF_ALPHA : SPD_REF_ALPHA / 8.0f;
            spdRef += (encNow - spdRef) * refAlpha;
        }
        // 落ちやすいカーブの区間は、エンコーダで測った速さの上限を決める(電池の強さで速さが変わっても、同じ速さで入る)。
        // 上限は、普通の電池で完走した走り(data0274, 0285)のその区間の最大の速さ。充電したての電池だとこれを超えて落ちた(data0280 など)
        // 場所や時間ではなく、カメラの遠くの行(TRACE_FAR_ROW)のずれでカーブのきつさを見て、きついほど速さの上限を下げる(どのコースでも同じ考え方で働く)。
        // |遠くのずれ| が CURVE_SPD_FROM 以下なら上限なし、CURVE_SPD_FROM〜CURVE_SPD_TO で CURVE_SPD_HI → CURVE_SPD_LO
        float spdCap = 999.0f;
        {
            int af = abs(deviationMedianFar);
            if (af > CURVE_SPD_FROM)
            {
                float r = (float)(af - CURVE_SPD_FROM) / (float)(CURVE_SPD_TO - CURVE_SPD_FROM);
                if (r > 1.0f)
                    r = 1.0f;
                spdCap = CURVE_SPD_HI - (CURVE_SPD_HI - CURVE_SPD_LO) * r;
            }
        }
        // 上限はなめらかに変える(下げるのは CURVE_CAP_DOWN、戻すのは CURVE_CAP_UP ずつ、1ms ごと)。
        // コマごとに遠くのずれが変わって上限が上下し、カーブの中でブレーキをかけたり戻したりしてガタガタした(data0313: カーブ中の出力の動き 0.51 → 0.75)
        {
            static float capSmooth = CURVE_SPD_HI;
            float target = (spdCap < CURVE_SPD_HI) ? spdCap : CURVE_SPD_HI;
            if (target < capSmooth)
            {
                capSmooth -= CURVE_CAP_DOWN;
                if (capSmooth < target)
                    capSmooth = target;
            }
            else
            {
                capSmooth += CURVE_CAP_UP;
                if (capSmooth > target)
                    capSmooth = target;
            }
            spdCap = (spdCap >= 999.0f && capSmooth >= CURVE_SPD_HI) ? 999.0f : capSmooth;
        }
        float spdTarget = SPD_TARGET_ENC;
        if (spdTarget > spdCap - 1.0f)
            spdTarget = spdCap - 1.0f;
        float spdBrake = SPD_BRAKE_ENC;
        if (spdBrake > spdCap)
            spdBrake = spdCap;
        if (encNow >= SPD_VALID_ENC)
        {
            spdMotor += (spdTarget - encNow) * SPD_RATE;
        }
        if (encNow > spdBrake)
        {
            spdMotor -= (encNow - spdBrake) * SPD_BRAKE_RATE * ((spdCap < 999.0f) ? SPD_CAP_BRAKE_MUL : 1.0f);
        }
        // 下り坂: ブレーキの速さを DOWNHILL_OVER 以上こえているときは、出力の下限を DOWNHILL_MOTOR_MIN まで下げる。
        // 下限 50 のままだと、下り坂で速さが 44〜47 まで上がり、坂の下のカーブで外へ出た(安定版 data0389: 目標 34 なのに 44)。
        // 上り坂では速さが目標より遅いので、この条件には入らない
        float motorMin = (encNow > SPD_BRAKE_ENC + DOWNHILL_OVER) ? DOWNHILL_MOTOR_MIN : SPD_MOTOR_MIN;
        if (spdMotor < motorMin)
            spdMotor = motorMin;
        if (spdMotor < SPD_MOTOR_MIN && encNow <= SPD_BRAKE_ENC)
            spdMotor += SPD_DOWNHILL_BACK; // 速さが戻ったら下限 50 まで少しずつ戻す
        if (spdMotor > SPD_MOTOR_MAX)
            spdMotor = SPD_MOTOR_MAX;
        // 電池の強さ(直線の 速さ ÷ 出力)を測って、上限をどれだけ引き上げるか(battComp)を決める
        static float battK = BATT_K_REF;
        if (abs(msd_handle) <= 3 && motorSpeed >= 75 && encNow >= 10.0f)
            battK += (encNow / (float)motorSpeed - battK) * BATT_K_ALPHA;
        float battComp = (battK > 0.01f) ? BATT_K_REF / battK : 1.0f;
        if (battComp < 1.0f)
            battComp = 1.0f;
        if (battComp > BATT_COMP_MAX)
            battComp = BATT_COMP_MAX;
        float zoneCap = 100.0f;
        if (zoneKind == 2 && cnt1 >= ZONE_LANE_FROM_MS && cnt1 < ZONE_LANE_TO_MS)
            zoneCap = ZONE_LANE_MOTOR;
        else if (zoneKind == 2 && cnt1 >= ZONE_LANE_TO_MS && cnt1 < ZONE_LCURVE_TO_MS)
            zoneCap = ZONE_LCURVE_MOTOR;
        if (zoneKind == 1 && cnt1 >= ZONE_CRANK_FROM_MS && cnt1 < ZONE_CRANK_TO_MS)
            zoneCap = (cnt1 < ZONE_CRANK_EARLY_TO_MS) ? ZONE_CRANK_EARLY_MOTOR : ZONE_CRANK_MOTOR;
        if (zoneKind == 3)
            zoneCap = ZONE_START_MOTOR;
        if (zoneKind == 5 && cnt1 < ZONE_LCRANK_MS)
            zoneCap = ZONE_LCRANK_MOTOR;
        if ((zoneKind == 2 || zoneKind == 4) && cnt1 < ZONE_RECOVER_MS)
            zoneCap = ZONE_RECOVER_MOTOR;
        else if (zoneKind == 4 && cnt1 < ZONE_RLANE_CURVE_TO_MS)
            zoneCap = ZONE_RLANE_CURVE_MOTOR;
        else if (zoneKind == 2 && cnt1 < ZONE_LANE_FROM_MS)
            zoneCap = ZONE_LLANE_CLIMB_MOTOR;
        // 区間の出力の上限をまとめて ZONE_CAP_ADD だけ上げる(レーンチェンジから戻った直後は上げない)
        if (zoneCap < 100.0f && !((zoneKind == 2 || zoneKind == 4) && cnt1 < ZONE_RECOVER_MS))
        {
            zoneCap += ZONE_CAP_ADD;
            if (zoneCap > 100.0f)
                zoneCap = 100.0f;
        }
        // レーンチェンジから戻った直後(ZONE_RECOVER_MS)は引き上げない。引き上げると出力が 81〜84 → 90〜96 になり、
        // 線が見えない時間が長くなって(82〜133ms → 161ms)、右レーンのあと奥の結束バンド側へふくらんだ(data0326〜0331: ずれ 70 以上が 15 回中 8 回)
        if (zoneCap < 100.0f && !((zoneKind == 2 || zoneKind == 4) && cnt1 < ZONE_RECOVER_MS))
        {
            zoneCap *= battComp; // 電池が弱いときは区間の上限を引き上げる
            if (zoneCap > 100.0f)
                zoneCap = 100.0f;
        }
        if (zoneMotor > zoneCap)
            zoneMotor -= ZONE_SLEW;
        else if (zoneMotor < zoneCap)
            zoneMotor += ZONE_SLEW;
        if (encNow >= ZONE_BRAKE_ENC || encNow > spdCap)
        {
            if (zoneMotor > spdMotor)
                zoneMotor = spdMotor;
            zoneMotor -= ZONE_BRAKE_RATE;
            if (zoneMotor < ((spdMotor < ZONE_BRAKE_MIN) ? spdMotor : ZONE_BRAKE_MIN))
                zoneMotor = (spdMotor < ZONE_BRAKE_MIN) ? spdMotor : ZONE_BRAKE_MIN; // 下り坂で spdMotor が 50 より下がったときは、そこまで下げてよい
        }
        motorSpeed = (int)((spdMotor < zoneMotor) ? spdMotor : zoneMotor);
        {
            int curveDev = abs(deviationMedian23);
            if (abs(deviationMedianFar) > curveDev)
                curveDev = abs(deviationMedianFar);
            float target = CURVE_TOP - CURVE_K * curveDev;
            if (target < CURVE_MIN)
                target = CURVE_MIN;
            target *= battComp; // 電池が弱いときはカーブの出力の上限も引き上げる
            if (target > 100.0f)
                target = 100.0f;
            if (target < curveCap)
                curveCap = target;
            else
            {
                curveCap += CURVE_RELEASE;
                if (curveCap > target)
                    curveCap = target;
            }
            if (motorSpeed > (int)curveCap)
                motorSpeed = (int)curveCap;
        }
        float upTh = spdRef * SPD_UP_RATIO;
        if (spdFast < upTh && abs(msd_handle) <= SPD_UP_HANDLE_MAX)
        {
            int upAdj = (int)((upTh - spdFast) * SPD_UP_GAIN);
            if (upAdj > SPD_UP_MAX)
                upAdj = SPD_UP_MAX;
            int upLimit = (int)(SPD_UP_MOTOR_MAX * battComp); // 電池が弱いときは上り坂の上限も引き上げる
            if (upLimit > 100)
                upLimit = 100;
            if (zoneCap < 100.0f && (int)zoneCap + SPD_UP_OVER_ZONE < upLimit)
                upLimit = (int)zoneCap + SPD_UP_OVER_ZONE;
            if (motorSpeed < upLimit)
            {
                motorSpeed += upAdj;
                if (motorSpeed > upLimit)
                    motorSpeed = upLimit;
            }
        }
        logSpdAdj = motorSpeed - motorAcsel;
        logSpdFast = (int)(spdFast * 10);
        logSpdRef = (int)(spdRef * 10);
    }
    if (encBad && motorSpeed > ENC_BAD_MOTOR_MAX)
        motorSpeed = ENC_BAD_MOTOR_MAX;
}

// 舵を決める。返した値を handle() に渡す
int traceSteer(void)
{
    int myHandleVal;
    {
        // 速いほど、手前の偏差のゲインを下げて遠くのゲインを上げ、D(揺れ止め)を強くする。速さ 25 で今までどおり、35 で最大。
        // 速さ 35 で手前・遠く・D を同じ割合で強くしていたら、S 字で偏差 ±60 の揺れが止まらず外れた(data0247)
        float w = (spdFast - TRACE_FAR_SPD_REF) / TRACE_GAIN_SPAN;
        if (w < 0.0f)
            w = 0.0f;
        if (w > 1.0f)
            w = 1.0f;
        nearScale = 1.0f - TRACE_NEAR_CUT * w;
        farScale = 1.0f + TRACE_FAR_ADD * w;
        dScale = 1.0f + TRACE_D_ADD * w;
    }
    if ((((zoneKind == 2 || zoneKind == 4) && cnt1 < LANE_LOCK_MS) || ((zoneKind == 1 || zoneKind == 5) && cnt1 < crankLockMs)) && laneLocked)
    {
        myHandleVal = (int)(-laneLockX * LANE_LOCK_GAIN);
        if (zoneKind == 2 || zoneKind == 4)
        {
            myHandleVal = (int)(-(laneLockX * LANE_LOCK_GAIN + laneLockD * LANE_LOCK_D));
            if (myHandleVal > LANE_LOCK_HANDLE_LIM)
                myHandleVal = LANE_LOCK_HANDLE_LIM;
            if (myHandleVal < -LANE_LOCK_HANDLE_LIM)
                myHandleVal = -LANE_LOCK_HANDLE_LIM;
        }
    }
    else if (traceTrap && abs(deviationMedian23) < TRACE_TRAP_DEV_MAX && abs(traceTrackX) >= TRACE_TRAP_FAR && abs(deviationMedianFar) < TRACE_TRAP_CURVE_MAX)
        myHandleVal = (int)(-traceTrackX * TRACE_TRAP_GAIN);
    else
    {
        myHandleVal = deviationMedian23 * (((zoneKind == 2 || zoneKind == 4) && cnt1 < LANE_RECOVER_GAIN_MS) ? LANE_RECOVER_GAIN : TRACE_P * nearScale) + deviationMedianFar * TRACE_FAR_K * farScale + deviationD23 * TRACE_D * dScale;
        // ずれが大きいとき(きついカーブで外へふくらみかけたとき)だけ、超えた分に比例して舵を足す。小さいずれ(直線)は今までどおり。
        // 右クランク後の S 字で、ずれ 50〜70 になっても舵が 10〜18 しか切れず、線が画面の外へ出て落ちた(data0383)
        int bigDev = abs(deviationMedian23);
        if (bigDev > TRACE_BIG_FROM)
            myHandleVal += (int)((deviationMedian23 > 0 ? 1.0f : -1.0f) * (bigDev - TRACE_BIG_FROM) * TRACE_BIG_K);
    }
    // 線が画面の端から外へ消えたとき(偏差が大きかった直後に 0 になった)は、消えた側へ LOST_STEER まで切り続ける(最長 LOST_MS)。
    // 右クランク後の 1 つ目の S 字で、偏差 ±70 のあと線が見えなくなり、舵 13〜16 のまま戻れず外へ出た(data0294, 0295, 0296)
    {
        static int bigHandle = 0;
        static int lostMs = 0;
        bool normal = !((((zoneKind == 2 || zoneKind == 4) && cnt1 < LANE_LOCK_MS) || ((zoneKind == 1 || zoneKind == 5) && cnt1 < crankLockMs)) && laneLocked);
        if (abs(deviationMedian23) >= LOST_FROM)
        {
            bigHandle = myHandleVal;
            lostMs = 0;
        }
        else if (deviationMedian23 == 0 && bigHandle != 0 && normal && lostMs < LOST_MS)
        {
            lostMs++;
            myHandleVal = (bigHandle > 0) ? LOST_STEER : -LOST_STEER;
        }
        else if (deviationMedian23 != 0)
        {
            bigHandle = 0;
            lostMs = 0;
        }
    }
    return myHandleVal;
}

void intTimer(void)
{
    static int counter = 0; // Only variable for image process
    unsigned char b;
    int myHandleVal;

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
        if (msd_l >= 50 && msd_r >= 50)
        {
            encBadRate += (((encoder.getCnt() <= 3) ? 1.0f : 0.0f) - encBadRate) * ENC_BAD_ALPHA;
            encBad = (encBadRate > ENC_BAD_RATE);
        }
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
        // レーンチェンジ(53〜55)は、検出の行・中心線の行を手前(近く)にする。奥のセンターラインに吸われない
        else if(pattern == 53 || pattern == 54 || pattern == 55)createLineFlag(24 + LANE_ROW_DOWN);
        // クランクを探す間(23)は 1 行遠くで線を見つけ、少し早めに曲げ始める。手前の速さを 25 → 28 に上げたら、右クランクで外の白線の近くまでふくらんだ(動画 263)
        else if (pattern == 23)
            createLineFlag(CRANK_DETECT_ROW);
        else createLineFlag(24); // ラインを検出する行数)
                            // }
        createHandleVal();

        break;

    case 6:
        MTU2TCNT_0 = 0;
        break;

    case 10:

        // 【修正②】log_noがLOG_NUMを超えないようにする（配列あふれ防止）
        if (endflag == false && log_no < LOG_NUM)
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
            log_data[log_no].spdAdj = logSpdAdj;
            log_data[log_no].spdFast = logSpdFast;
            log_data[log_no].spdRef = logSpdRef;
            log_data[log_no].thr = logThreshold;
            log_data[log_no].thMax = (int)trackMax;
            log_data[log_no].thLo = (int)trackLo;
            log_data[log_no].thHoldF = thHold ? 1 : 0;
            log_data[log_no].cntL = logLeftCount;
            log_data[log_no].cntR = logRightCount;
            log_data[log_no].brightN = logBrightTotal;
            log_data[log_no].cntL2 = logLeftCount2;
            log_data[log_no].cntR2 = logRightCount2;
            log_data[log_no].dev23 = deviationMedian23;
            log_data[log_no].zone = zoneKind;
            log_data[log_no].laneH = (pattern == 11) ? deviationMedianFar * 10 : (int)(laneTurnHandle * 10.0f);
            log_data[log_no].lineRef = logLeftCount8 * 100 + logRightCount8; // 列の名前は lineRef のまま。左8×100+右8
            log_data[log_no].cntLc = logLeftCountC;
            log_data[log_no].cntRc = logRightCountC;
            log_data[log_no].brightN8 = logBrightTotal8;
            log_data[log_no].dev10 = allDeviation[10];
            log_data[log_no].dev14 = allDeviation[14];
            for (int i = 0; i < 160; i++)
            {
                log_data[log_no].imageData0[i] = getImage(i, (pattern >= 53 && pattern <= 55) ? LANE_TURN_SCAN_ROW : 60);
            }

            log_no++;
        }
        break;

    default:
        break;
    }

    // LED(rgb) on the GR-peach board
    led_m_process(); // LEDの点滅処理を行う

    if (debug_mode != 0 || initFlag != 0)
    {
        return; // デバッグモードなら、ここで割り込み終了
                // 走行プログラムは実行しない
    }

    // モータドライブ基板のLED2個は、スタートバーの反応チェック用 スタート時にLEDが点灯するようにセットする
    led_out(((bar & 0x80) >> 6) | (bar & 0x01));

    // GR-PEACHのUSER_LED(赤色)は、sensor_inp関数の中心2個のどれかが"1"なら、点灯する
    USER_LED = sensor_inp(0x18) != 0x00 ? 1 : 0;

    // 【修正①】log_mode == 2 の条件を削除（log_modeが2になる経路がなかったため）
    if (pattern >= 11 && pattern <= 100 && user_button_get() == 1)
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
                log_mode = 1; // ログファイルオープン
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
        traceCheckMarks(); // クロス・ハーフを見つけたら、次の動き(pattern)を決める
        
        traceSpeed();      // 速さ(アクセル・ブレーキ・カーブの減速)を決めて motorSpeed に入れる
        motor(motorSpeed, motorSpeed);
        myHandleVal = traceSteer(); // 舵の角度を決める
        handle(myHandleVal);

        if (encoder.getCourseCount() >= 1120 * 200)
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
        // クランクに入る速さをそろえるブレーキ。ふだんは出力 60 で進み、エンコーダの速さが CRANK_APPROACH_ENC(先頭の設定)より
        // 速ければ、速いぶんだけ出力を下げる(下げすぎたら逆転してブレーキ)。電池が元気でも冷たくても、同じ速さでクランクに入れる。
        // 前の版は決まった出力(motor(60, 60) など)だったので、電池の強さで曲がり始めの速さが変わり、外へふくらむ回があった
        {
            int mp = crankApproachMotor(60, CRANK_APPROACH_ENC);
            motor(mp, mp);
        }
        myHandleVal = allDeviation[20] * 0.2;
        handle(myHandleVal);
        if (cnt1>= 130 && !lineflag_left && !lineflag_right)
        {
            lineflag_left=0;
            lineflag_right=0;
            motor(60, 60);
            pattern = 23;
            crankCandTime = -1;
            crankBaseL = -1.0f; // 左右の光り方の基準(下で最初のコマから作る)
            cnt1 = 0;
            encoder.clear();
        }
        break;

    case 23:
        // クロスライン後のトレース、クランク検出

        // 左クランクの候補は、左が探し始めの基準より CRANK_CAND_RISE 以上増えたときだけ。車が線の右にずれてセンターラインが左の窓に入ると、
        // 左がふだんから 15〜19 光っていて、右クランクの横線が映り始めたコマ(行全体 76)で候補になり、左に曲がって落ちた(data0024 12/1、data0405)。
        // 候補で左に決めて曲がれた 4 回は、どれも基準から 9〜10 増えていた
        if (crankCandTime < 0 && logBrightTotal >= CRANK_CAND_N_MIN && logLeftCount >= CRANK_CAND_L_MIN && logRightCount <= CRANK_CAND_R_MAX &&
            (crankBaseL < 0.0f || logLeftCount - crankBaseL >= CRANK_CAND_RISE))
        {
            crankCandTime = cnt1;
        }
        // 左右とも光ったときは、探し始めてからの左右の光り方(基準)と比べて、増えた側をクランクの向きにする。
        // 右レーンのあとで車が線の右にずれると、センターラインが左の窓に入って左がふだんから 16〜24 光り、
        // 右クランクの横線で左右とも 29 になったとき、左を先に見る決まりで左クランクと読んで落ちた(data0014 12/1、ほかに data0318)。
        // 過去のクランク 441 回のうち、左右とも光ったまま左と決めた 17 回は、すべて曲がれていなかった。差がはっきりしないときは決めずに次のコマを待つ
        if (logBrightTotal < CRANK_BASE_N_MAX)
        {
            if (crankBaseL < 0.0f)
            {
                crankBaseL = logLeftCount;
                crankBaseR = logRightCount;
            }
            else
            {
                crankBaseL += (logLeftCount - crankBaseL) * 0.3f;
                crankBaseR += (logRightCount - crankBaseR) * 0.3f;
            }
        }
        crankForce = 0; // 1: 右、-1: 左、0: いつもの判定
        crankWait = false;
        if ((lineflag_left && lineflag_right) || (logLeftCount >= CRANK_LINE_MIN && logRightCount >= CRANK_LINE_MIN))
        {
            float bl = (crankBaseL < 0.0f) ? 0.0f : crankBaseL;
            float br = (crankBaseL < 0.0f) ? 0.0f : crankBaseR;
            float dl = logLeftCount - bl;
            float dr = logRightCount - br;
            if (dr - dl >= CRANK_BOTH_DIFF)
                crankForce = 1;
            else if (dl - dr >= CRANK_BOTH_DIFF)
                crankForce = -1;
            else
                crankWait = true;
        }
        if (!crankWait && (crankForce == -1 || (crankForce == 0 && (lineflag_left || (logLeftCount >= CRANK_LINE_MIN && !lineflag_right) ||
            (crankCandTime >= 0 && cnt1 - crankCandTime >= CRANK_CAND_WAIT_MS && !lineflag_right && logRightCount < CRANK_LINE_MIN)))))
        {
            // while (1) {
            //     motor(0, 0);
            // }
            // 左クランクと判断]
            cnt1 = 0;
            led_m(100, 1, 1, 0);
            handle(25);
        
            crankLeftMs = (zoneKind == 3) ? (CRANK_LEFT_MS + CRANK_LEFT_START_EXTRA_MS) : CRANK_LEFT_MS;
            motor(-100, 100);
            crankNewSeen = false;
            crankTrackValid = false;
            crankEndReady = false;
            crankLockMs = CRANK_LOCK_MS;
            pattern = 31;
            encoder.clear();
            break;
        }
        if (!crankWait && (crankForce == 1 || (crankForce == 0 && (lineflag_right || (logRightCount >= CRANK_LINE_MIN && !lineflag_left)))))
        {

            // 右クランクと判断
            cnt1 = 0;
            led_m(100, 0, 1, 1);
            crankRightMs = (cnt1 < CRANK_FAST_P23_MS) ? CRANK_RIGHT_FAST_MS : CRANK_RIGHT_MS;
            handle(-23);
            motor(100, -90);
            crankNewSeen = false;
            crankTrackValid = false;
            crankEndReady = false;
            crankLockMs = CRANK_LOCK_MS; // 右レーン後の右クランクだけ長く追いかける処理(CRANK_LOCK_LONG_MS)は、練習コースの左ハーフ専用なのでやめた
            pattern = 41;
            encoder.clear();
            break;
        }
        else if (encoder.getTotalCount() * ENC_SCALE >= 700 || cnt1 >= CRANK_SEARCH_MAX_MS) // 探す距離の上限も、前の輪ゴムの数え方で 700
        {
            pattern = 11;
        }
        // クランクを探しているあいだも、速さを CRANK_APPROACH_ENC にそろえる(ふだんの出力は 45。速ければ下げる。case 22 と同じ)
        {
            int mp = crankApproachMotor(45, CRANK_APPROACH_ENC);
            motor(mp, mp);
        }
        myHandleVal = allDeviation[20] * 0.2;
        handle(myHandleVal);
        break;

    case 31:
        // 左クランククリア処理　安定するまで少し待つ

        led_m(100, 1, 0, 1);
        // 左クランクは出口の偏差が +36〜+64 と曲がり不足が続いたため(data0049, 0059, 0062, 0073)、410ms から 460ms に延ばした
        // 新しい線(センターライン)が入ってきたのに、まだ真ん中寄り(-40)まで来ていないときも、2 本見えていても最大 CRANK_LEFT_MORE_MS 回し続ける。
        // 2 本見えたら延長しない決まりだったので、センターラインが左端 -73 に入ってきたばかりの 467ms で回すのをやめ、回り足りずに外へ落ちかけた(data0334)。
        // data0279〜0334 の 70 回の左クランクで、この延長が働くのは 9 回(どれも出口でセンターラインが -47〜-74 に残っていた回)
        if ((cnt1 >= CRANK_END_MIN_LEFT_MS && crankEndReady) || cnt1 >= crankLeftMs + CRANK_END_EXTEND_MS + ((!crankBothSeen || (crankNewSeen && !crankEndReady)) ? CRANK_LEFT_MORE_MS : 0))
        {
            //while(1) motor(0, 0);
            encoder.clear();
            pattern = 11;
            zoneKind = 5;
            laneLocked = false;
            zoneMotor = ZONE_LCRANK_MOTOR;
            cnt1 = 0;
            resetFlag = true;
        }
        break;
    case 41:
        // 右クランククリア処理　安定するまで少し待つ
        led_m(100, 0, 1, 1);
        if ((cnt1 >= CRANK_END_MIN_MS && crankEndReady) || cnt1 >= crankRightMs + CRANK_END_EXTEND_MS)
        {
           // while(1) motor(0, 0);
            encoder.clear();
            pattern = 11;
            zoneKind = 1;
            laneLocked = false;
            zoneMotor = ZONE_CRANK_EARLY_MOTOR;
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

        // レーンチェンジに入る速さをそろえるブレーキ。ふだんは出力 40 で、エンコーダの速さが LANE_APPROACH_ENC(先頭の設定)より
        // 速ければ、そのぶん出力を下げる。旋回は決まった時間なので、入る速さがそろえば毎回同じだけ寄る
        {
            int mp = crankApproachMotor(40, LANE_APPROACH_ENC);
            // ハーフを読んだ直後(HALF_SOFT_MS)は、クロスに読み直されるかもしれないので全力の逆転はかけない。
            // 右クランクのクロスを最初の 1 コマだけハーフと読み、速さ 41 から -40 の逆転のあとクランクのブレーキも重なって車が前のめりになり、
            // カメラに線が映らなくなってクランクを曲がれなかった(data0363, 0373, 0374。最初からクロスと読んだ 0348・0356・0358 は曲がれた)
            if (cnt1 < HALF_SOFT_MS && mp < HALF_SOFT_MOTOR)
                mp = HALF_SOFT_MOTOR;
            motor(mp, mp);
        }
        myHandleVal = allDeviation[28 + LANE_ROW_DOWN] * LANE_GAIN_52; // 偏差の行も近くにする。近くを見ているのでゲインを下げた(先輩のアドバイス。元 0.32)
        handle(myHandleVal);
        if (cnt1 >= lineSkipDistance && !lineflag_left && !lineflag_right)
        {
            pattern = 53;
            cnt1 = 0;
            laneCutSeen = -1;
        }
        // 反対側だけが 1 フレーム映ったときにクロスとみなして 22 へ行くのは、やめた。
        // 中心線の帯が窓に寄ってきて片側だけ満たすことがあり、左レーンチェンジが「クロス→クランク」に化けた
        // (実車 data0051: 左を検出した直後に右だけ映った / data0056: 右の誤検出の直後に左が映った)。
        // クロスは左右が同じフレームで両方映ったとき(lineflag_cross)だけにする
        // ただし、ハーフを読んで 36ms 以内に反対側が強く光ったら(反対側 26 以上・行全体 95 以上)、クロスが 2 コマに分かれて映ったとみなす。
        // 速いとクロスの右と左が別のコマに映り、最初のコマだけでハーフと読んでレーンチェンジして落ちた(実車 data0226, 0228)。
        // data0100〜0228 の 41 回この形になり、39 回は本物のクロス(今の処理でクロスにできていた)、残り 2 回が落ちた回で、本物のハーフは 0 回
        if (cnt1 <= HALF_TO_CROSS_MS && logBrightTotal >= HALF_TO_CROSS_N_MIN && ((laneHandleVal < 0) ? logLeftCount : logRightCount) >= HALF_TO_CROSS_OPP_MIN)
        {
            pattern = 22;
            break;
        }
        if (lineflag_cross == 1 || logBrightTotal >= CROSS_N_MIN || (logLeftCount2 >= CROSS_NEAR_P52_MIN && logRightCount2 >= CROSS_NEAR_P52_MIN && logBrightTotal >= CROSS_NEAR_P52_N))
        {
            pattern = 22;
            break;
        }
        if(cnt1>1500)
        {
            pattern =11;
            cnt1=0;
            break;
        }
        break;

    case 53:
        // ハーフライン後のトレース、レーンチェンジ

        if(cnt1>1800)
        {
            pattern =11;
            cnt1=0;
            break;
        }
        // 切れ目を読んだら、直進(54)を挟まず、そのまま曲げる(55)
        if (laneCutSeen < 0 && !lineflag_center && cnt1 >= LANE_CUT_GUARD_MS)
            laneCutSeen = cnt1;
        if ((laneCutSeen >= 0 && cnt1 >= laneCutSeen + laneTurnDelay) || cnt1 >= laneCutMax)
        {

            pattern = 55;
            laneTurnHandle = laneHandleVal;
            if (laneHandleVal < 0)
            {
                float slope = (float)(lanePos[0] - lanePos[3]);
                float pos = (lanePos[0] + lanePos[1] + lanePos[2] + lanePos[3]) / 4.0f;
                float extra = 0.0f;
                if (slope > LANE_SLOPE_FROM)
                {
                    extra = (slope - LANE_SLOPE_FROM) * LANE_SLOPE_GAIN;
                    if (extra > LANE_SLOPE_MAX)
                        extra = LANE_SLOPE_MAX;
                }
                if (pos < LANE_POS_FROM)
                {
                    float less = (LANE_POS_FROM - pos) * LANE_POS_GAIN;
                    if (less > LANE_POS_MAX)
                        less = LANE_POS_MAX;
                    extra -= less;
                }
                if (zoneKind == 3)
                    extra -= LANE_RIGHT_START_LESS;
                laneTurnHandle = laneHandleVal - extra;
            }
            else
            {
                float pos = (lanePos[0] + lanePos[1] + lanePos[2] + lanePos[3]) / 4.0f;
                float extra = 0.0f;
                if (pos > LANE_LEFT_POS_OVER)
                {
                    extra = -(pos - LANE_LEFT_POS_OVER) * LANE_LEFT_POS_GAIN;
                    if (extra < -LANE_LEFT_LESS_MAX)
                        extra = -LANE_LEFT_LESS_MAX;
                }
                else if (pos < LANE_LEFT_POS_UNDER)
                {
                    extra = (LANE_LEFT_POS_UNDER - pos) * LANE_LEFT_POS_GAIN;
                    if (extra > LANE_LEFT_MORE_MAX)
                        extra = LANE_LEFT_MORE_MAX;
                }
                laneTurnHandle = laneHandleVal + extra;
            }
            led_m(100, 1, 0, 0);

            cnt1 = 0;
            laneLost = false;
            laneTurnSeen = false;
            break;
        }
        // 切れ目を探しているあいだも、速さを LANE_APPROACH_ENC にそろえる(ふだんの出力は 60。速ければ下げる。case 52 と同じ)
        {
            int mp = crankApproachMotor(60, LANE_APPROACH_ENC);
            motor(mp, mp);
        }
        myHandleVal = allDeviation[28 + LANE_ROW_DOWN] * LANE_GAIN_53; // 偏差の行も近くにする。近くを見ているのでゲインを下げた(先輩のアドバイス。元 0.2)
        handle(myHandleVal);
        
        break;

    case 55:

        handleFine(laneTurnHandle);
        motor(laneMotorPowerLeft, laneCounterMotorPowerRight);
        // 曲げて進むと、切れていた(手前の行の)センターラインが、新しい位置で見えてくる。
        // いったん切れたあとにセンターラインが見えたら、通常トレースへ復帰する(最短 LANE_MIN_MS)
                // 見えなかったときのために、laneMaxMs を最長とする
        if (!lineflag_center)
        {
            laneLost = true;
        }
        if (cnt1 > laneMaxMs || (laneLost && lineflag_center && cnt1 >= LANE_MIN_MS) || (laneTurnSeen && cnt1 >= LANE_MIN_MS))
        {
           // while(1) motor(0, 0);
            pattern = 11;
            zoneKind = (laneHandleVal > 0) ? 2 : 4;
            laneLocked = false;
            zoneMotor = ZONE_RECOVER_MOTOR;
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
// クランク・レーンチェンジの手前で使う出力の計算(case 22・23・52・53 から呼ぶ)。
//   base   … ふだんの出力(%)
//   target … そろえたい速さ(エンコーダの値)。CRANK_APPROACH_ENC か LANE_APPROACH_ENC
// エンコーダの速さが target より 1 速いごとに、出力を CRANK_APPROACH_K(7)ずつ下げる。下限は CRANK_APPROACH_MIN(-40 = 逆転のブレーキ)。
//   例: base 60・target 28 で、速さ 31 なら 60 - 3 × 7 = 39。速さ 36 なら 60 - 8 × 7 = 4。速さ 28 以下なら 60 のまま
// エンコーダが 0〜3 を読んだコマは数え損ねとみなし、直前の値を使う。エンコーダが壊れた(encBad)ときは base をそのまま返す
int crankApproachMotor(int base, int target)
{
    if (encBad)
        return base; // エンコーダが壊れたら、速さでのブレーキはしない(決まった出力)
    static int encGoodA = 0;
    int e = encoder.getCnt();
    if (e >= ENC_VALID_MIN)
        encGoodA = e;
    else
        e = encGoodA;
    e = (int)(e * ENC_SCALE + 0.5f); // 新しい輪ゴムの数え方を、24 秒台で走ったときの数え方にそろえる
    int m = base;
    if (e > target)
        m = base - (e - target) * CRANK_APPROACH_K;
    if (m < CRANK_APPROACH_MIN)
        m = CRANK_APPROACH_MIN;
    return m;
}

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
// handle Function
//------------------------------------------------------------------//
void handle(int angle)
{
    msd_handle = -angle;
    // When the servo move from left to right in reverse, replace "-" with "+"
    MTU2TGRD_0 = SERVO_CENTER - angle * HANDLE_STEP;
}

// 小数の角度を指定できる handle。ログの舵は整数になる
void handleFine(float angle)
{
    msd_handle = -(int)angle;
    MTU2TGRD_0 = SERVO_CENTER - (int)(angle * HANDLE_STEP);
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
// 線の検出(1 コマに 1 回、intTimer から呼ぶ)。いまも使っている。
//   ・その時の明るさに合わせて、線のしきい値を自動で決める(下の trackMax・trackLo。決め方の値は先頭の設定の TH_RATIO など)
//   ・しきい値より明るい画素を数えて、クロス・左右のハーフ・センターラインのフラグ(lineflag_cross など)を立てる
//   ・レーンチェンジのあと・クランクのあとに追いかける線や、切れ目の位置もここで探す
// 前は、この中の数字(最大の明るさ × 0.98 など)を直接変えてしきい値を合わせていたが、いまは自動で合わせるので、
// 光の加減を変えたいときは先頭の TH_RATIO を変える。この中を直すと、クロス・ハーフの判定全部に影響するので、いじらない
void createLineFlag(int rowNum)
{
    static int crossDetectCount=0;
    volatile int crosslineWidth = 58; //48 クロスラインの検出に中心から何列のデータを使うか指定(コースの幅より外側のデータを使わないため)
    volatile int centerWidth = 54;    // 中心線があるかの検出に中心から何列のデータを使うか指定(中心線の幅数)

    if(pattern<=4)centerRowNum = 18;
    else if(pattern == 53)centerRowNum = LANE_CUT_ROW; // 切れ目は遠くで読む
    else if(pattern == 54 || pattern == 55)centerRowNum = 25 + LANE_ROW_DOWN; // 中心線の行も近くにする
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
    else crossCountThreshold = crosslineWidth - 3.5; // 画像のクロスラインのカウント数の閾値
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
   else
   {
       // その日その時の光に合わせて、線の明るさのしきい値を自動で決める。
       //   trackMax … 線(白)の明るさの移動平均(各フレームの最大輝度を追いかける)
       //   trackLo  … 地面(線ではない部分)の明るさの移動平均
       //   しきい値 = trackLo + (trackMax - trackLo) * TH_RATIO
       // 最大輝度が trackMax の TH_DARK_DROP 倍より急に下がったフレーム(影・線が見えない・白飛び)は、
       // 平均を更新せず前の値でしきい値を決める。それが TH_HOLD_MAX フレーム続いたら、本当に暗くなったとみて追従する
       float frameLo = trackLo;
       {
           float loSum = 0;
           int loN = 0;
           for (int x = IMAGE_CENTER - crosslineWidth / 2; x < IMAGE_CENTER + crosslineWidth / 2; x++)
           {
               int v = bigImageData[x][rowNum];
               if (v < maxBrightness * 0.8f)
               {
                   loSum += v;
                   loN++;
               }
           }
           if (loN > 0)
               frameLo = loSum / loN;
       }
       if (!thInit)
       {
           trackMax = maxBrightness;
           trackLo = frameLo;
           thInit = true;
       }
       thHold = (maxBrightness < trackMax * TH_DARK_DROP);
       if (thHold)
       {
           thHoldCnt++;
           if (thHoldCnt > TH_HOLD_MAX)
           {
               trackMax += (maxBrightness - trackMax) * TH_ALPHA;
               trackLo += (frameLo - trackLo) * TH_ALPHA;
           }
       }
       else
       {
           thHoldCnt = 0;
           trackMax += (maxBrightness - trackMax) * TH_ALPHA;
           trackLo += (frameLo - trackLo) * TH_ALPHA;
       }
       // 線の明るさの平均が下がりすぎると、地面との差がなくなって、ノイズが線に見える(実車 data0071: 二周目の
       // 下り坂で平均が 211→161 まで下がり、しきい値 155〜190 で右 29 画素の偽の検出)。下限を設ける
       if (trackMax < TH_MAX_MIN)
           trackMax = TH_MAX_MIN;
       // そのコマで線が少し暗く映ったら(いつもの TH_FRAME_MIN 倍以上の明るさのとき)、そのコマの明るさを基準にしきい値を下げる。
       // 暖色系の照明や朝の光で線が暗めに映っても見落とさないため。線が映っていない暗いコマ(TH_FRAME_MIN 倍未満)では下げない
       float thMaxUse = trackMax;
       if (maxBrightness >= trackMax * TH_FRAME_MIN && maxBrightness < trackMax)
           thMaxUse = (float)maxBrightness;
       float thr = trackLo + (thMaxUse - trackLo) * TH_RATIO;
       if (thr < trackLo + TH_MIN_GAP)
           thr = trackLo + TH_MIN_GAP;
       brightnessThreshold = (int)thr;
   }
   logThreshold = brightnessThreshold;
    // 白く飛んだコマ: 行の平均が地面より FRAME_BAD_AVG 以上明るいのに、一番明るいところが FRAME_BAD_MAX に届かない(線が白く光っていない)。
    // 右クランクの手前の白いクロスを通ると、カメラの明るさの自動調整が振れて、0.3 秒くらい画面全体が灰色になり、線と地面の差がなくなった
    // (data0373, 0374, 0378, 0379)。完走した回(0303, 0307, 0348, 0375, 0377)では 0〜0.2% のコマしか当てはまらない
    {
        int rowSum = 0;
        for (int x = 0; x < IMAGE_WIDTH; x++)
            rowSum += imageData[x];
        frameBad = (pattern > 4) && ((float)rowSum / IMAGE_WIDTH > trackLo + FRAME_BAD_AVG) && (maxBrightness < FRAME_BAD_MAX);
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
    // 通常トレース中は、センターラインを 1 本追い続ける(線が 2 本映ったときに、どちらがセンターラインか分かるように)
    if (pattern == 11)
    {
        int bands[8];
        int nb = 0;
        int x = 0;
        while (x < IMAGE_WIDTH)
        {
            if (getImage(x, LANE_ROW_SCAN) > brightnessThreshold)
            {
                int start = x;
                while (x < IMAGE_WIDTH && getImage(x, LANE_ROW_SCAN) > brightnessThreshold)
                {
                    x++;
                }
                int width = x - start;
                if (width >= 8 && width <= 70 && nb < 8)
                    bands[nb++] = (start + x) / 2 - IMAGE_CENTER;
            }
            else
            {
                x++;
            }
        }
        int nearCount = 0;
        for (int i = 0; i < nb; i++)
        {
            if (abs(bands[i]) <= TRACE_TRACK_NEAR)
                nearCount++;
        }
        if (nb == 1 && nearCount == 1)
        {
            traceTrackX = bands[0];
            traceTrackValid = true;
        }
        else if (traceTrackValid)
        {
            int pick = 999;
            for (int i = 0; i < nb; i++)
            {
                if (abs(bands[i] - traceTrackX) <= TRACE_TRACK_JUMP && (pick == 999 || abs(bands[i] - traceTrackX) < abs(pick - traceTrackX)))
                    pick = bands[i];
            }
            if (pick != 999)
                traceTrackX = pick;
        }
        traceTrap = traceTrackValid && nb >= 2 && nearCount == 0;
    }
    else
    {
        traceTrackValid = false;
        traceTrap = false;
    }
    // レーンの旋回中は、遠くの行で新しい線が曲がった側の端から入ってくるのを探す
    if (pattern == 55 && cnt1 >= LANE_MIN_MS)
    {
        int x = 0;
        while (x < IMAGE_WIDTH)
        {
            if (getImage(x, LANE_TURN_SCAN_ROW) > brightnessThreshold)
            {
                int start = x;
                while (x < IMAGE_WIDTH && getImage(x, LANE_TURN_SCAN_ROW) > brightnessThreshold)
                {
                    x++;
                }
                int width = x - start;
                int center = (start + x) / 2 - IMAGE_CENTER;
                if (width >= 8 && width <= 70)
                {
                    if ((laneHandleVal < 0 && center >= LANE_TURN_SEEN) || (laneHandleVal > 0 && center <= -LANE_TURN_SEEN))
                        laneTurnSeen = true;
                }
            }
            else
            {
                x++;
            }
        }
    }
    // クランク中は、曲がった側の端から入ってくる新しい線の位置を見て、回し終わりを決める
    if ((pattern == 31 || pattern == 41) && cnt1 >= CRANK_END_FROM_MS && !frameBad) // 白く飛んだコマは使わない
    {
        int minC = 999;
        int maxC = -999;
        int cb[8];
        int ncb = 0;
        int x = 0;
        while (x < IMAGE_WIDTH)
        {
            if (getImage(x, LANE_ROW_SCAN) > brightnessThreshold)
            {
                int start = x;
                while (x < IMAGE_WIDTH && getImage(x, LANE_ROW_SCAN) > brightnessThreshold)
                {
                    x++;
                }
                int width = x - start;
                int center = (start + x) / 2 - IMAGE_CENTER;
                if (width >= 8 && width <= 70)
                {
                    if (ncb < 8)
                        cb[ncb++] = center;
                    if (center < minC)
                        minC = center;
                    if (center > maxC)
                        maxC = center;
                }
            }
            else
            {
                x++;
            }
        }
        // 曲がった側の端から入ってきた新しい線を、出口まで追い続ける(出口で線が 2 本映ったとき、どちらが新しい線か分かるように)
        if (!crankTrackValid)
        {
            if (pattern == 41 && maxC != -999 && maxC >= CRANK_END_SEEN)
            {
                crankTrackX = maxC;
                crankTrackValid = true;
            }
            if (pattern == 31 && minC != 999 && minC <= -CRANK_END_SEEN)
            {
                crankTrackX = minC;
                crankTrackValid = true;
            }
        }
        else
        {
            int pk = 999;
            for (int i = 0; i < ncb; i++)
            {
                if (abs(cb[i] - crankTrackX) <= 50 && (pk == 999 || abs(cb[i] - crankTrackX) < abs(pk - crankTrackX)))
                    pk = cb[i];
            }
            if (pk != 999)
                crankTrackX = pk;
        }
        if (pattern == 41 && maxC != -999)
        {
            if (maxC >= CRANK_END_SEEN)
                crankNewSeen = true;
            else if (crankNewSeen && maxC <= CRANK_END_X)
                crankEndReady = true;
        }
        if (pattern == 31)
            crankBothSeen = (minC != 999 && minC <= -35 && maxC >= CRANK_END_OUTER);
        if (pattern == 31 && minC != 999)
        {
            if (minC <= -CRANK_END_SEEN)
                crankNewSeen = true;
            else if (crankNewSeen && minC >= -CRANK_END_X && (maxC >= CRANK_END_OUTER || cnt1 >= CRANK_END_ONE_LINE_LEFT_MS || abs(minC) <= CRANK_END_CENTER))
                crankEndReady = true;
        }
    }
    // レーン復帰の直後は、曲がった側から入ってきた線を追い続ける
    if (pattern == 11 && (((zoneKind == 2 || zoneKind == 4) && cnt1 < LANE_LOCK_MS) || ((zoneKind == 1 || zoneKind == 5) && cnt1 < crankLockMs)))
    {
        int dir = (zoneKind == 4) ? 1 : -1; // 右レーンのあとは右から、左レーンのあとは左から線が入ってくる
        int pick = 999;
        int x = 0;
        while (x < IMAGE_WIDTH)
        {
            if (getImage(x, LANE_ROW_SCAN) > brightnessThreshold)
            {
                int start = x;
                while (x < IMAGE_WIDTH && getImage(x, LANE_ROW_SCAN) > brightnessThreshold)
                {
                    x++;
                }
                int width = x - start;
                int center = (start + x) / 2 - IMAGE_CENTER;
                if (width >= 8 && width <= 70)
                {
                    if (!laneLocked)
                    {
                        // 右クランクの出口で線が 2 本映ったら、右の線をつかむ。左の線(外側の縁)をつかむと左へ切り、曲がり足りないまま外へ落ちた
                        // (実車 data0157, 0169 は左を選んで落ちた。2 本映って成功した 9 回はすべて右の線だった)
                        // クランク中に新しい線を追えていたら、それに近い線をつかむ。曲がりすぎて新しい線が反対側へ流れたときに、
                        // 左クランクで左端の縁をつかんで外へ落ちた(実車 data0222)
                        if ((zoneKind == 1 || zoneKind == 5) && crankTrackValid)
                        {
                            if (abs(center - crankTrackX) <= 60 && (pick == 999 || abs(center - crankTrackX) < abs(pick - crankTrackX)))
                                pick = center;
                        }
                        else if (zoneKind == 1)
                        {
                            if (pick == 999 || center > pick)
                                pick = center;
                        }
                        // 左クランクは左右反対で、2 本映ったら左の線をつかむ。真ん中に近い右の線(+35)をつかんで外へ落ちた(実車 data0175)
                        // 2 本映って成功した回(data0136, 0147, 0154, 0158, 0162, 0166, 0176)はすべて左の線だった
                        else if (zoneKind == 5)
                        {
                            if (pick == 999 || center < pick)
                                pick = center;
                        }
                        else if (((zoneKind == 2 || zoneKind == 4) && center * dir >= LANE_LOCK_FROM) && (pick == 999 || abs(center) < abs(pick)))
                            pick = center;
                    }
                    else
                    {
                        if (abs(center - laneLockX) <= LANE_LOCK_JUMP && (pick == 999 || abs(center - laneLockX) < abs(pick - laneLockX)))
                            pick = center;
                    }
                }
            }
            else
            {
                x++;
            }
        }
        if (pick != 999)
        {
            int dd = laneLocked ? (pick - laneLockX) : 0;
            if (dd > LANE_LOCK_D_MAX)
                dd = LANE_LOCK_D_MAX;
            if (dd < -LANE_LOCK_D_MAX)
                dd = -LANE_LOCK_D_MAX;
            laneLockD = dd;
            laneLockX = pick;
            laneLocked = true;
        }
        else
        {
            laneLockD = 0;
        }
    }
    // 52・53 では線の位置を記録する。曲げ始めのハンドルの補正に使う
    if (pattern == 52 || pattern == 53)
    {
        int best = 999;
        int x = 0;
        while (x < IMAGE_WIDTH)
        {
            if (getImage(x, LANE_ROW_SCAN) > brightnessThreshold)
            {
                int start = x;
                while (x < IMAGE_WIDTH && getImage(x, LANE_ROW_SCAN) > brightnessThreshold)
                {
                    x++;
                }
                int width = x - start;
                int center = (start + x) / 2 - IMAGE_CENTER;
                if (width >= 8 && width <= 70 && abs(center) < abs(best))
                {
                    best = center;
                }
            }
            else
            {
                x++;
            }
        }
        if (best != 999)
        {
            lanePos[3] = lanePos[2];
            lanePos[2] = lanePos[1];
            lanePos[1] = lanePos[0];
            lanePos[0] = best;
        }
    }
    // 新しい数え方(まだ判定には使わず、ログに出して今の数え方と比べる)
    // 1. 中心線の位置を基準に左右を数える。車が左右にずれると、画面の中央で数える今の方法では、ハーフの一部が範囲の外に出る
    //    中心線は、ふつうの幅(6〜30)の帯で、前の位置から 25 以内のものだけで更新する(ハーフが重なって太くなったコマでは前の位置のまま)
    {
        int bestX = 999;
        int x = 0;
        while (x < IMAGE_WIDTH)
        {
            if (imageData[x] > brightnessThreshold)
            {
                int start = x;
                while (x < IMAGE_WIDTH && imageData[x] > brightnessThreshold)
                    x++;
                int width = x - start;
                int c = (start + x) / 2 - IMAGE_CENTER;
                if (width >= 6 && width <= 30 && abs(c - lineRefX) <= 25 && (bestX == 999 || abs(c - lineRefX) < abs(bestX - lineRefX)))
                    bestX = c;
            }
            else
            {
                x++;
            }
        }
        if (bestX != 999)
            lineRefX = bestX;
        if (pattern != 11)
            lineRefX = 0; // 通常トレース以外では中央に戻しておく
        int lc = 0, rc = 0;
        for (int x = IMAGE_CENTER + lineRefX - crosslineWidth / 2; x < IMAGE_CENTER + lineRefX + crosslineWidth / 2; x++)
        {
            if (x < 0 || x >= IMAGE_WIDTH)
                continue;
            if (imageData[x] > brightnessThreshold)
            {
                if (x < IMAGE_CENTER + lineRefX)
                    lc++;
                else
                    rc++;
            }
        }
        logLineRef = lineRefX;
        logLeftCountC = lc;
        logRightCountC = rc;
    }
    // 2. 8 行ぶんの最大で行全体を数える。車が斜めを向くと、横線のハーフは画面で斜めに映り、4 行の帯からはみ出す
    {
        int n8 = 0, l8 = 0, r8 = 0;
        int ref = IMAGE_CENTER + lineRefX;
        for (int x = 0; x < IMAGE_WIDTH; x++)
        {
            int m = 0;
            for (int y = rowNum - 2; y < rowNum + 6; y++)
            {
                int v = getImage(x, y);
                if (v > m)
                    m = v;
            }
            if (m > brightnessThreshold)
            {
                n8++;
                // 中心線を基準にした左右(8 行の最大)。ハーフが 4 行の帯に半分しかかからなかったコマでも、8 行なら光った側が埋まる
                if (x >= ref - crosslineWidth / 2 && x < ref)
                    l8++;
                else if (x >= ref && x < ref + crosslineWidth / 2)
                    r8++;
            }
        }
        logBrightTotal8 = n8;
        logLeftCount8 = l8;
        logRightCount8 = r8;
    }
    logLeftCount = leftCount; // ログ用
    logRightCount = rightCount;
    {
        // 10 行手前の行も数えてログに出す。中心線の帯の寄り(縦に長い)は手前の行にも出るが、
        // ハーフライン(横線)は一瞬しか出ないはずなので、次のログで見分けられるか確かめる
        int l2 = 0, r2 = 0;
        for (int x = IMAGE_CENTER - crosslineWidth / 2; x < IMAGE_CENTER; x++)
        {
            if (getImage(x, rowNum + 10) > brightnessThreshold)
                l2++;
        }
        for (int x = IMAGE_CENTER; x < IMAGE_CENTER + crosslineWidth / 2; x++)
        {
            if (getImage(x, rowNum + 10) > brightnessThreshold)
                r2++;
        }
        logLeftCount2 = l2;
        logRightCount2 = r2;
    }
    {
        int brightTotal = 0;
        for (int x = 0; x < IMAGE_WIDTH; x++)
        {
            if (imageData[x] > brightnessThreshold)
                brightTotal++;
        }
        logBrightTotal = brightTotal;
    }

    // クロスライン判定(ライトラインとレフトラインが検出されてたらクロスライン判定)
    if (lineflag_right == true && lineflag_left == true)
    {
        lineflag_cross = true;
    }
    else
    {
        lineflag_cross = false;
    }
    // クロスのあと・クランクを探しているあいだ(22, 23)は、白く飛んだコマで線を見つけたことにしない(クランクの向きを読み違えないため)
    if (frameBad && (pattern == 22 || pattern == 23))
    {
        lineflag_left = false;
        lineflag_right = false;
        lineflag_cross = false;
        logLeftCount = 0;
        logRightCount = 0;
        logBrightTotal = 0;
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
    // 起点は、前のコマで一番下のほうに見つけた線の位置(seedX)。毎回画面の中央から探すと、カメラの角度がずれて線が中央から外れたとき、
    // コースの縁の線を拾って、追う線がまんなかの線と縁の線の間を行ったり来たりした(data0002 12/1: ずれ +34 → -49 → -9 → -57 → +30 → -70)
    static int seedX = IMAGE_CENTER;
    if (pattern != 11)
        seedX = IMAGE_CENTER; // 通常トレース以外(クランク・レーンチェンジなど)は、これまでどおり中央から
    DIFF_leftDiffPoint[IMAGE_BOTTOM_EDGE][0] = seedX - 10;  // 左側差分の始まり
    DIFF_rightDiffPoint[IMAGE_BOTTOM_EDGE][0] = seedX + 10; // 右側差分の始まり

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

    // 次のコマの起点(seedX)を更新する。下から SEED_ROW_UP 行上で、左右の端の間が線の幅(SEED_W_MIN〜SEED_W_MAX)なら、その真ん中へ少し寄せる。
    // 線が見つからないときや、中央から SEED_MAX 以上離れたときは、中央へ戻していく(縁の線に張りついたままにしないため)
    {
        int hy = IMAGE_BOTTOM_EDGE - SEED_ROW_UP;
        int lx = DIFF_leftDiffPoint[hy][CALK_cntLeftCenterValue[hy]];
        int rx = DIFF_rightDiffPoint[hy][CALK_cntRightCenterValue[hy]];
        int w = rx - lx;
        int cx = (lx + rx) / 2;
        if (pattern == 11 && w >= SEED_W_MIN && w <= SEED_W_MAX && abs(cx - IMAGE_CENTER) <= SEED_MAX)
            seedX = (seedX * 2 + cx) / 3;
        else
            seedX = (seedX * 3 + IMAGE_CENTER) / 4;
    }

    // 端を下の行からたどるので、途中でノイズの端を拾うと線が動いていなくても偏差が 1 フレームだけ跳び、舵が振られる
    // (実車 data0102: 線は同じ位置のまま 偏差 -3→16→-4、舵 0→-4→0)。中央値で単発の跳びを捨てる。遅れは最大 1 フレーム
    {
        static int devHistory[3] = {0, 0, 0};
        devHistory[2] = devHistory[1];
        devHistory[1] = devHistory[0];
        devHistory[0] = allDeviation[23];
        int a = devHistory[0], b = devHistory[1], c = devHistory[2];
        int lo = (a < b) ? a : b;
        int hi = (a < b) ? b : a;
        int median = (c < lo) ? lo : ((c > hi) ? hi : c);
        {
            // ずれの動き(揺れ止めに使う)は、1 コマ前とではなく 2 コマ前との差の半分にする。直線でも 23 行目のずれは 1 コマごとに 10〜15 跳ぶことがあり
            // (線は動いていない)、揺れ止め 0.6 がその跳びに反応して舵が細かく切り返した(data0032 12/1: 直線で 1 秒に 7 回)。2 コマで見ると跳びは半分になり、
            // 本当に線が動いているときの向きと大きさはほぼ変わらない(遅れは半コマ)
            static int medPrev1 = 0;
            int dd = (median - medPrev1) / 2;
            medPrev1 = deviationMedian23;
            if (dd > TRACE_D_MAX)
                dd = TRACE_D_MAX;
            if (dd < -TRACE_D_MAX)
                dd = -TRACE_D_MAX;
            deviationD23 = dd;
        }
        {
            static int medAbs[HALF_CURVE_FRAMES] = {0};
            static int medPos = 0;
            int mx = 0;
            for (int i = 0; i < HALF_CURVE_FRAMES; i++)
                if (medAbs[i] > mx)
                    mx = medAbs[i];
            devAbsPrev3 = mx; // 今のフレームより前の HALF_CURVE_FRAMES フレーム
            medAbs[medPos] = (median < 0) ? -median : median;
            medPos = (medPos + 1) % HALF_CURVE_FRAMES;
        }
        deviationMedian23 = median;
    }
    // 遠くの行の偏差も同じく中央値でとる(カーブの入口を早く見つけて、早めに舵を切るため)
    {
        static int farHistory[3] = {0, 0, 0};
        farHistory[2] = farHistory[1];
        farHistory[1] = farHistory[0];
        farHistory[0] = allDeviation[TRACE_FAR_ROW];
        int a = farHistory[0], b = farHistory[1], c = farHistory[2];
        int lo = (a < b) ? a : b;
        int hi = (a < b) ? b : a;
        deviationMedianFar = (c < lo) ? lo : ((c > hi) ? hi : c);
    }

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

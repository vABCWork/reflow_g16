#include "iodefine.h"
#include  "misratypes.h"
#include  "timer.h"
#include  "control.h"


uint8_t slg_rl;		// SLGからRLへの信号
uint8_t pre_slg_rl;     // 1つ前のSLGからRLへの信号

uint8_t   mode_run_stop;	// 1: Run 出力有り, 0: Stop(出力 = 0)
uint8_t   pre_mode_run_stop;	// 1つ前のモード

uint8_t	  step_num;	// 0:Stop, 1:80℃まで昇温,2:60秒待ち,3:140℃まで昇温,4:10秒待ち,5:出力=0%

uint8_t  flg_cnt_min;		// 1: 1分計測中,  0:計測中でない状態

float32_t  pid_pv_temp;     	// 現在の温度  [℃]
float32_t  pre_pid_pv_temp;    
float32_t  pid_sv_temp;		// 目標温度　[℃] 


float32_t  pid_pv;		// 現在値 (0～1) pid_pv_temp/TEMP_RANGE
float32_t  pid_sv;		// 目標値 (0～1) pid_sv_temp/TEMP_RANGE


float32_t  pid_kp;		// 比例ゲイン Kp

float32_t  pid_i;		// 積分時間 

float32_t  pid_ts;		// サンプルタイム(Ts)= 演算周期

float32_t   pid_en;		// 偏差 pv-sp (今回)　
float32_t   pid_en1;		// 偏差 (前回)(1制御周期前)( 1[msec[前)

float32_t   pid_mv;		// PID演算後の出力(今回) (0～1.0)
float32_t   pid_mv1;		// PID演算後の出力(前回)
float32_t   pid_delta_mv;	// 出力の変化分


//  PIDパラメータ初期設定
//
void pid_para_ini(void)
{
	pid_sv_temp = 80.0;	// 目標 温度[℃]
	
	pid_kp = 0.1;		// 比例ゲイン

	pid_i = 20.0;		//  積分時間 20.0[sec]

	pid_ts = 0.2;		// 200[msec] = 0.2[sec]
		
	pid_en1 = 0.0;
	pid_mv1 = 0.0;
	
	step_num = 0;
	
	
}

//  リフロー制御処理　( 演算周期 200[msec] )
//    各Stepでの処理  
//       0:Stop, 
//       1:80℃まで昇温,
//       2:60秒待ち,
//       3:140℃まで昇温,
//       4:10秒待ち,
//       5: 出力=0%
//
// ・MV値と PWM出力
//   PWM周期は、200[msec] タイマch0 TDR00 = 50000 - 1
//   Duty（ON期間)は タイマch1 TDR01で設定
//
//  pid_mv : PWM出力: TDR01 
//    0.0  :  0[%]  :  0
//    0.5  :  50[%] : 25000
//    1.0  : 100[%] : 50000
//

void reflow_control(void)
{
	uint16_t pwm_mv;
	
	pre_slg_rl = slg_rl;
	pre_pid_pv_temp = pid_pv_temp;
	
	slg_rl =   P13_bit.no7;   // SLGからの信号更新

	if (slg_rl == 0 ) {	  // 今回 Low
	    	mode_run_stop = 0;  // STOP モード
		step_num = 0;	    // Step0
	}
	else {			  // 今回 High
	   if ( pre_slg_rl == 0 ) {  // 前回 Low
	   	mode_run_stop = 1;  // Run モード
		pid_sv_temp = 80.0;  // SV=80℃
		step_num = 1;	    // Step1(80℃まで昇温)に設定
	   }
	}
	
	if (( step_num == 1 ) || ( step_num == 3 )) { //　昇温時に PI制御
		pid_control();	   // 制御演算
	}
	else{
		pid_mv = 0.0;	    // 出力 0%
	}
	
	pwm_mv = 50000.0 * pid_mv;
	TDR01 = pwm_mv;		// PWM Duty設定
	
	
	if ( step_num == 0 ) {
	}
	else if ( step_num == 1 ){ // 80℃まで昇温
		step1_proc();	   // 80℃を超えたらタイマ開始, Step2にする
	}
	else if ( step_num == 2 ){ // 60秒待ち
		step2_proc();	   // 60秒経過後、Step3にする
	}
	else if ( step_num == 3 ){ // 140℃まで昇温
		step3_proc();	   // 140℃超えたらタイマ開始、Step4にする
	}
	else if ( step_num == 4 ){ // 10秒待ち
		step4_proc();	   // 10秒経過後、Step0にする
	}
	

}

//
// Step1での処理
//  80℃の到達ならば、60秒計測タイマを開始し、Step2にする。
//　
void step1_proc(void)
{
	if (( pre_pid_pv_temp > 79.0 ) && ( pid_pv_temp > 79.0 )) {  // 今回と前回 80℃以上
	   
	   	TS0L_bit.no2 = 1;	// タイマ ch2カウント開始
		
		step_num = 2;
	 }
}

//
// Step2での処理
//  60秒経過したら、step3にする。
//  SVは140℃に設定
//
void step2_proc(void)
{
	 if ( cnt_1_sec > 59 ) {   // 60秒経過
        
		TT0L_bit.no2 = 1;	// タイマ ch2カウント停止
		cnt_1_sec = 0;
		
		step_num = 3;	
		pid_sv_temp = 140.0;
	  }
}

//
// Step3での処理
//  140℃の到達ならば、10秒計測タイマを開始し、Step4にする。
//　
void step3_proc(void)
{
	if (( pre_pid_pv_temp > 139.0 ) && ( pid_pv_temp > 139.0 )) {  // 今回と前回 140℃以上
	   
	   	TS0L_bit.no2 = 1;	// タイマ ch2カウント開始
		
		step_num = 4;
	 }
}


//
// Step4での処理
//  10秒経過したら、step5にする。
//  SVは20℃に設定
//
void step4_proc(void)
{
	 if ( cnt_1_sec > 9 ) {   // 10秒経過
	        
		TT0L_bit.no2 = 1;	// タイマ ch2カウント停止
		cnt_1_sec = 0;
		
		pid_sv_temp = 20.0;  // SV=20℃
		step_num = 0;	
	  }
}


//
//    制御演算　 ( 演算周期 200[msec] )
//    速度型 PID (PI制御）
//
//    MVn = ΔMVn + MVn-1
//　今回の出力　= 出力変化分 + 1演算周期前の出力 + 
//
//  ΔMVn = Kp*( En - En1 ) + Kp * ( Ts/Ti ) * En
// 出力変化分 = P動作出力変化分 +　I動作出力変化分 
//
//    Kp:比例ゲイン,  Ti:積分時間,  Ts:演算周期
//
void pid_control(void)
{
		
	pid_sv =  pid_sv_temp / TEMP_RANGE;    // 0.0～1.0の範囲(0～100%)にスケーリング
	pid_pv =  pid_pv_temp / TEMP_RANGE;
	
	pid_en = pid_sv - pid_pv;  	// 偏差 En = SV - PV
	
	if ( mode_run_stop == 1 ) {  // Runモードの場合
	    
	   if ( pid_i == 0.0 ) {    // P動作
	      pid_delta_mv = pid_kp * ( pid_en - pid_en1 );
	    }
	    else{                   // PI動作
	      pid_delta_mv = pid_kp * ( pid_en - pid_en1 ) +  pid_kp * (  pid_ts / pid_i ) * pid_en;
	    }
	      pid_mv = pid_mv1 + pid_delta_mv;
	      
	      if ( pid_mv > 1.0 ) {	// 1.0(=100[%])を超える場合
	      	pid_mv = 1.0;		// 100[%]
	      }
	      else if ( pid_mv < 0.0 ) {
	      	 pid_mv = 0.0;
	      }
	}
	else {		// Stopモードの場合
	  pid_mv = 0;
	}
	 
	
	pid_en1 = pid_en;	// 次回に、現在の値を1つ前の値として使用
	pid_mv1 = pid_mv;
}


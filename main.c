
#include   "iodefine.h"
#include   "misratypes.h"
#include "timer.h"
#include  "interval_timer_12bit.h"
#include  "delay.h"
#include   "iic.h"
#include   "temp_cal.h"
#include   "control.h"
#include   "uart.h"

// メイン処理
// 

void main(void)
{
	uart_0_ini();   // TXD0,RXD0の初期化
	
	iic_ini();	// IICAの初期設定
	slg_47011_adres_ini(); //SLG47011 I2Cスレーブアドレスの設定
	
	interval_timer_12bit_ini();	// 12bit インターバルタイマの起動
	
	pid_para_ini();		// PIDパラメータ初期設定
	
	timer_array_ini();	// タイマアレイユニット 動作クロック設定
	timer_ch0_ch1_ini();	// ch0,ch1初期化 (P02 PWM出力用) 	
	timer_ch2_ini();	// ch2初期化 ( 1秒のインターバルタイマ )
	
	__EI();			// 割り込み許可
	
	while(1)
	{
	  WDTE = 0xac;		       // ウオッチドック　カウンタのクリア
		 
	  if ( flg_interval == 1 ) {   // 200msec毎  
		  
	      flg_interval = 0;		// 周期(200msec)フラグのクリア
	    
	      slg_47011_buffer_rd(0);    //　SLG47011(1個目)から読み出し 550[usec]
	      slg_47011_buffer_rd(1);    //　SLG47011(2個目)から読み出し
	      slg_47011_buffer_rd(2);    //　SLG47011(3個目)から読み出し 
	      slg_47011_buffer_rd(3);    //　SLG47011(4個目)から読み出し
	      
	      slg_temp_cal(0);	   //  SLG(1個め) データによる温度計算  25[msec]
	      slg_temp_cal(1);	   //  SLG(2個め) データによる温度計算  15[msec]
	      slg_temp_cal(2);	   //  SLG(3個め) データによる温度計算  25[msec]
	      slg_temp_cal(3);	   //  SLG(4個め) データによる温度計算  15[msec]
	  
	    
	      pre_pid_pv_temp = pid_pv_temp;  // 更新前に1つ前の値としてコピー
	      pid_pv_temp = slg_ch0_temp[0];  // 制御用のPV値 = SLG(1個目)のch0
	      
	      reflow_control();		// 制御演算
	  }
		
		  
	  if ( rcv_over == 1 ) {	// コマンド受信完了
		comm_cmd();		// レスポンス作成、送信
	   	rcv_over = 0;		// コマンド受信フラグのクリア
		
	   }
	}
	
}

//
// 未使用な割り込みに、登録される関数
//  「リンク・オプション→出力コード→ベクタ・テーブル空き領域のアドレス」で _Dummy とする。
//
//　( コンパイル後、RETI(61 FC))　
//
#pragma interrupt Dummy
void Dummy(void)
{
}





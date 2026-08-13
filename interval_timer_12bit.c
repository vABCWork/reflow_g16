
#include "iodefine.h"
#include "misratypes.h"

#include "interval_timer_12bit.h"

uint8_t flg_interval;

// intera_timerをベクタアドレス(INIT=0x0038)に登録
#pragma interrupt INT_interval_timer(vect=INTIT)


// インターバルタイマ割り込み処理 (200msec毎に発生)
//     
void INT_interval_timer(void)
{
	flg_interval = 1;
	
}


// インターバルタイマ 12bitの初期設定 (200msec) 　
//　
void interval_timer_12bit_ini(void)
{
	OSMC = 0x10;		// 周辺機能へのサブシステム・クロック供給許可, 低速オンチップ・オシレータ・クロック（fIL）(15 [KHz])をインターバルタイマへ供給　

	TMKAEN = 1;		// 12 ビット・インターバル・タイマへ入力クロック供給 (周辺イネーブル・レジスタ0（PER0）のビット 7 )
	
        ITMC = 2999;		// 3000 - 1 count ( 15[KHz], 1clock=1/15 [msec] , 3000 count/ 15 = 200 [msec])

	ITMC = ITMC | 0x8000;      // RINTE:カウンタ動作開始
	
	ITMK = 0;		// 12 ビット・インターバル・タイマ割り込みのマスクをクリア
	
} 
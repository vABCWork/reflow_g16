#include   "iodefine.h"
#include   "misratypes.h"

#include    "iic.h"


uint8_t slg_adrs[4];	 // IIC スレーブアドレス  7bitアドレス( 例:100 0000 = 0x40 ), 4個分

uint16_t slg_buffer_0[4];      // SLG47011 Buffer0 resultの値
uint16_t slg_buffer_1[4];      // SLG47011 Buffer1 resultの値

uint16_t slg_buffer_3[4];      // SLG47011 Buffer3 resultの値


volatile uint8_t iic_rcv_data[16];   // IIC受信データ
volatile uint8_t iic_sd_data[32];    // 送信データ
volatile uint8_t iic_sd_pt;	     // 送信データ位置
volatile uint8_t iic_rcv_pt;         // 受信データ位置

volatile uint8_t  iic_sd_num;	    // 送信データ数(スレーブアドレスを含む)
volatile uint8_t  iic_rcv_num;      // 受信データ数
volatile uint8_t  iic_com_over_fg;  // 1:STOPコンディションの検出時

volatile uint8_t  iic_int_cnt;     // 割り込み発生回数


// IICA 割り込み処理プログラムの先頭アドレスを、INTIICA0(0x0002C)へ登録
#pragma interrupt INT_iica(vect=INTIICA0)

// IICA 割り込み処理 
//  スレーブからのACK受信(またはNACK受信）または
//  ACKの送信時、この割り込みに入る。
//
void INT_iica(void)
{
	
     iic_int_cnt = iic_int_cnt + 1;		// 割り込み発生回数のインクリメント
     
     if ( SPD0 == 1 ) {		// ストップコンディション検知している。  
     	
	 iic_com_over_fg = 1;	// IIC通信完了フラグのセット	
	
	 return;
      }
      
      if ( iic_int_cnt == 1  ) {   // 1回目の割り込みの場合
        if ( ACKD0 == 1 ) {	   // ACK受信
	    IICA0 = iic_sd_data[iic_sd_pt];     // データの送信
	    iic_sd_pt++;			 // 送信位置の更新
	}
	else{			    // NACK受信
	    SPT0 = 1;		    // ストップ・コンディション発行
	}
      }
              
      else if ( iic_int_cnt == 2  ) {   // 2回目の割り込み
      
	    IICA0 = iic_sd_data[iic_sd_pt];     // データの送信
	    iic_sd_pt++;			 // 送信位置の更新
       }
      
       else if ( iic_int_cnt == 3 ) {		// 3回目の割り込み
	    iica_start_condition();		// スタートコンディションの発行
		
            IICA0 = iic_sd_data[iic_sd_pt];    // スレーブアドレスの送信(R/#W=1)
            iic_sd_pt++;		       // 送信位置の更新
       }
       
       else if ( iic_int_cnt == 4 ) {	// 4回目の割り込み
            WTIM0 = 0;              // 受信動作のため 8クロック立ち下がりで割り込み発生するように設定
	       
	    WREL0 = 1;		    // クロスストレッチの解除
	  
	}
	else if ( iic_int_cnt == 5 ) {	// 5回目の割り込み (8クロック立ち下がり)
	     
	    iic_rcv_data[iic_rcv_pt] = IICA0;	// 受信データの格納
	    iic_rcv_pt++;			// 受信位置の更新
	    
	    WREL0 = 1;		    // クロスストレッチの解除
	     
			
	 }
	 else if ( iic_int_cnt == 6 ) {		// 6回目の割り込み
	    iic_rcv_data[iic_rcv_pt] = IICA0;	// 受信データの格納
	    iic_rcv_pt++;			// 受信位置の更新
	 
	     ACKE0 = 0;		    // NACK送信
	     WTIM0 = 1;		    // 9 クロック目の立ち下がりで割り込み要求発に戻す。IICCTL00レジスタのbit3
	     WREL0 = 1;		    // クロスストレッチの解除
	 
	 }
	 
	  else if ( iic_int_cnt == 7 ) {	// 7回目の割り込み
	    
	    ACKE0 = 1;		// アクノリッジを許可
	    
	    SPT0 = 1;		// ストップ・コンディション発行
	  }
}

// SLG47011 I2Cスレーブアドレス(7 bit)の設定
//
void slg_47011_adres_ini(void)
{
	slg_adrs[0] = 0x08;	// SLG 1個目のI2Cアドレス
	slg_adrs[1] = 0x20;	// SLG 2個目
	slg_adrs[2] = 0x28;     // SLG 3個目
	slg_adrs[3] = 0x30;	// SLG 4個目
}


//  
//    SLG4701の Buffer0 result, Buffer1 result, Buffer3 result からのデータ読み出し
//   入力: slg_index ( 0～3 )
//
void slg_47011_buffer_rd( uint8_t slg_index )
{
	iica_rd_slg_47011( 0x2212, slg_adrs[slg_index] );  // Buffer0 result読み出し
	
	while( iic_com_over_fg != 1 ) {    // 送受信完了待ち
	}
	
	slg_buffer_0[slg_index] = iic_rcv_data[0];	// 受信データをバッファへ格納
	slg_buffer_0[slg_index] = ( slg_buffer_0[slg_index] << 8 ) | iic_rcv_data[1];

	
	iica_rd_slg_47011( 0x2224, slg_adrs[slg_index] );  // Buffer1 result読み出し
	while( iic_com_over_fg != 1 ) {    // 送受信完了待ち
	}
	
	slg_buffer_1[slg_index] = iic_rcv_data[0];	// 受信データをバッファへ格納
	slg_buffer_1[slg_index] = ( slg_buffer_1[slg_index] << 8 ) | iic_rcv_data[1];
	
	
	iica_rd_slg_47011( 0x2248, slg_adrs[slg_index] );  // Buffer3 result読み出し
	while( iic_com_over_fg != 1 ) {    // 送受信完了待ち
	}
	
	slg_buffer_3[slg_index] = iic_rcv_data[0];	// 受信データをバッファへ格納
	slg_buffer_3[slg_index] = ( slg_buffer_3[slg_index] << 8 ) | iic_rcv_data[1];
	
}


//  SLGからのデータ読み出し　(マスタ送受信)(割り込み使用)

// 入力: rd_adrs 読み出しアドレス　
//               Buffer0 result = 0x2212
//               Buffer1 result = 0x2224
//               Buffer2 result = 0x2236
//               Buffer3 result = 0x2248
//
//  iic_slv_adrs: SLGスレーブアドレス 7bitアドレス( 例:100 0000 = 0x40 )
//
// IIC 送信バッファ
//   　iic_sd_data[0] : スレーブアドレス(7bit) + 0(=wite)
//                [1] : 読み出しアドレス 上位バイト
//                [2] : 読み出しアドレス 下位バイト
//                [3] : スレーブアドレス(7bit) + Rdビット(1)  
//

void iica_rd_slg_47011(uint16_t rd_adrs, uint8_t iic_slv_adrs)
{
	
	iic_sd_pt = 0;	    // 送信データ位置
	iic_rcv_pt = 0;     // 受信データ位置
	iic_int_cnt = 0;    // 割り込み発生回数のクリア
	
	iic_sd_data[0] = ( iic_slv_adrs << 1 ) ;  // スレーブアドレスへ書き込み
	iic_sd_data[1] = ( rd_adrs >> 8 );
	iic_sd_data[2] = rd_adrs;
	iic_sd_data[3] = ( iic_sd_data[0] | 0x01);   // 読み出し用　スレーブアドレス 
		
	iica_sd_start();		// IICA 送信開始
	
}


//  IIC 送信開始
// MSTS0 : IICA ステータス・レジスタ0（IICS0）の bit7
//
void iica_sd_start(void)
{
	
	iic_sd_pt = 0;			// 送信データ位置クリア
	iic_rcv_pt = 0;                 // 受信データ位置クリア

	iic_com_over_fg = 0;	        // 通信完了フラグのクリア
	
	while ( IICBSY0 == 1 ) {	// バス解放待ち , IICBSY0 : IICA フラグ・レジスタ0（IICF0）の bit6 
	}

	iica_start_condition();		// スタートコンディションの発行

	
        IICA0 = iic_sd_data[iic_sd_pt];  // スレーブアドレスの送信
	
        iic_sd_pt++;			 // 送信位置の更新
					 // スレーブからのACK応答で、割り込みに入る 
	
}


//
// スタート(リスタート）コンディションの発行
//
void iica_start_condition(void)
{
		
	STT0 = 1;		// スタートコンディションの発行  (マスタ送信の開始)  IICCTL00のbit1
	
//	スタート・コンディションが生成されたかまたは拒絶されたかは、STCF0（IICF0 レジスタのビット7）で確認でき
//ます。STT0＝1 としてからSTCF0 がセット（1）されるまで5 クロックの時間がかかりますので、ソフトウェアにより
//この時間を確保してください p650
	
	__nop();
	__nop();
	__nop();
	__nop();
	__nop();
	__nop();
	
					// スタートコンディション発行できない場合、ループ
	while( STCF0 == 1 ) {		// スタート・コンディション発行できず、STT0 フラグ・クリア。STCF0（IICF0 レジスタのビット7）
	}
	
	while( STD0 == 0 ) {		// スタート・コンディションを検出待ち, IICA ステータス・レジスタ0（IICS0）の bit1
	}
	
}


// 
//  IICAの初期設定
//
//  使用端子: SCLA0 = P03
//            SDAA0 = P04
//
void iic_ini(void)
{
	IICA0EN = 1;		// シリアル・インターフェイス IICA へのクロック供給　(周辺イネーブル・レジスタ0（PER0）のbit4=1)
	IICE0 = 0;		// 動作停止  (IICCTL00レジスタ bit7 )の設定
	IICAMK0 = 1;		// IICA割り込み禁止 (MK1Lレジスタの bit4)
	IICAIF0 = 0;		// IICA割り込み要求フラグのクリア (IF1Lレジスタの bit4)
	
	IICAPR00 = 1;		// IICA 割り込みレベル = 3 (レベル0～3 :0が最高)
	IICAPR10 = 1;
	
	
	
				
	SMC0 = 1;		// ファースト・モードで動作（最大転送レート：400 kbps）, IICA コントロール・レジスタ01（IICCTL01）のbit3
	
	DFC0 = 1;		// デジタル・フィルタ・オン , IICA コントロール・レジスタ01（IICCTL01）のbit3
	
	SVA0 = 32;		// 自局アドレス（マスタ通信では使用しない)
	
	IICWL0 = 21;		// 転送クロック=400[KHz]設定 　Lowレベル幅
	IICWH0 = 20;		// Highレベル幅
	
				// IICA フラグ・レジスタ0（IICF0）
	STCEN0 = 1;		// ストップ・コンディションを検出せずに、スタート・コンディションを生成
	
	IICRSV0 = 1;		// 通信予約禁止 IICA フラグ・レジスタ0（IICF0）の bit0
	
	SPIE0 = 1;		// ストップ・コンディション検出で割り込み発生許可　IICCTL00レジスタのbit4
	
	WTIM0 = 1;		// クロック・ストレッチおよび割り込み要求発生の制御 
				// 9 クロック目の立ち下がりで割り込み要求発生。IICCTL00レジスタのbit3
				// マスタの場合：9 クロック出力後、クロック出力をロウ・レベルにしたままクロック・ストレッチ
				
	ACKE0 = 1;		// アクノリッジを許可。9 クロック期間中にSDAA0 ラインをロウ・レベルにする。IICCTL00レジスタのbit2
	
	
	p03_scla0_p04_sdaa0();  // 端子機能設定 (P03 = SCLA0, P04 = SDAA0) 
	
	
	
	IICAMK0 = 0;		// IICA割り込み許可 (MK1Lレジスタの bit4)
	
	IICE0 = 1;		// 動作許可　IICCTL00レジスタのbit7
	
	LREL0 = 1;		// 待機状態 IICCTL00レジスタのbit6
	
//	PM6_bit.no0 = 0;	// P60:出力モード
//	PM6_bit.no1 = 0;        // P61:出力モード
	
	                         // P60 = 1, P61 = 1にするとコマンドが発行されない。
//	P6_bit.no0 = 0;		// P60: 出力ラッチ = 0
//	P6_bit.no1 = 0;         // P61: 出力ラッチ = 0
	
}




//  IICA 端子設定
//   P03 = SCLA0, P04 = SDAA0 とする処理
//
// 1) P03 = SCLA0
//   PIOR (周辺I/O リダイレクション・レジスタ):   PIOR3 bit2 = 0
//   POM (ポート出力モード・レジスタ):  POM0 bit3 = 1  (N-ch オープン・ドレイン出力（VDD 耐圧）)
//   PMC (ポート・モード・コントロール・レジスタ): PMC0 bit3 = 0 (デジタル入出力（アナログ入力以外の兼用機能）)
//   PM (ポート・モード・レジスタ) : PM0 bit3= 0 (出力モード（出力バッファ・オン） )
//   P (ポート・レジスタ) : P0 bit3 = 0 (ロー・レベルを出力)
//   TSSEL(タッチ端子機能選択レジスタ) : TSSEL0 bit3 = 0 (タッチ端子機能以外（兼用機能）として使用)

// 2) P04 = SDAA0
//   PIOR (周辺I/O リダイレクション・レジスタ):  PIOR3 bit2 = 0
//   POM (ポート出力モード・レジスタ):  POM0 bit4 = 1  (N-ch オープン・ドレイン出力（VDD 耐圧）)
//   PMC (ポート・モード・コントロール・レジスタ): PMC0 bit4 = 0 (デジタル入出力（アナログ入力以外の兼用機能）)
//   PM (ポート・モード・レジスタ) : PM0 bit4 = 0  (出力モード（出力バッファ・オン)
//   P (ポート・レジスタ) : P0 bit4 = 0  (ロー・レベルを出力)
//   TSSEL(タッチ端子機能選択レジスタ) : TSSEL0 bit4 = 0 (タッチ端子機能以外（兼用機能）として使用)
//
//   資料: 「RL78/G16 ユーザーズマニュアル ハードウェア編」( R01UH0980JJ0110 Rev.1.10 )
//        「4.5.3 使用するポート機能および兼用機能のレジスタ設定例」より
//

void p03_scla0_p04_sdaa0(void)
{
	PIOR3 = PIOR3 & 0xfb;   // 使用端子の設定 PIOR32=0 (SCLA0 = P03 SDAA0 = P04)
	
				// P03設定
	POM0_bit.no3 = 0;       // N-ch オープン・ドレイン出力（VDD 耐圧）
	PMC0_bit.no3 = 0;	// デジタル入出力（アナログ入力以外の兼用機能）
	PM0_bit.no3 = 0;        // 出力モード（出力バッファ・オン）
	P0_bit.no3 = 0;		// ロー・レベルを出力
	TSSEL0_bit.no3 = 0;	// タッチ端子機能以外（兼用機能）として使用
	
				// P04設定
	POM0_bit.no4 = 0;       // N-ch オープン・ドレイン出力（VDD 耐圧）
	PMC0_bit.no4 = 0;	// デジタル入出力（アナログ入力以外の兼用機能）
	PM0_bit.no4 = 0;        // 出力モード（出力バッファ・オン）
	P0_bit.no4 = 0;		// ロー・レベルを出力
	TSSEL0_bit.no4 = 0;	// タッチ端子機能以外（兼用機能）として使用
	
	
}

// 32pin版
//  IICAの初期設定
//
//  使用端子: SCLA0 = P60
//            SDAA0 = P61
//
void iic_ini_32pin(void)
{
	IICA0EN = 1;		// シリアル・インターフェイス IICA へのクロック供給　(周辺イネーブル・レジスタ0（PER0）のbit4=1)
	IICE0 = 0;		// 動作停止  (IICCTL00レジスタ bit7 )の設定
	IICAMK0 = 1;		// IICA割り込み禁止 (MK1Lレジスタの bit4)
	IICAIF0 = 0;		// IICA割り込み要求フラグのクリア (IF1Lレジスタの bit4)
	
	IICAPR00 = 1;		// IICA 割り込みレベル = 3 (レベル0～3 :0が最高)
	IICAPR10 = 1;
	
	PIOR3 = PIOR3 & 0xf3;   // 使用端子の設定 PIOR33=0,PIOR32=0 (SCLA0 = P60, SDAA0 = P61)
	
				
	SMC0 = 1;		// ファースト・モードで動作（最大転送レート：400 kbps）, IICA コントロール・レジスタ01（IICCTL01）のbit3
	
	DFC0 = 1;		// デジタル・フィルタ・オン , IICA コントロール・レジスタ01（IICCTL01）のbit3
	
	SVA0 = 32;		// 自局アドレス（マスタ通信では使用しない)
	
	IICWL0 = 21;		// 転送クロック=400[KHz]設定 　Lowレベル幅
	IICWH0 = 20;		// Highレベル幅
	
				// IICA フラグ・レジスタ0（IICF0）
	STCEN0 = 1;		// ストップ・コンディションを検出せずに、スタート・コンディションを生成
	
	IICRSV0 = 1;		// 通信予約禁止 IICA フラグ・レジスタ0（IICF0）の bit0
	
	SPIE0 = 1;		// ストップ・コンディション検出で割り込み発生許可　IICCTL00レジスタのbit4
	
	WTIM0 = 1;		// クロック・ストレッチおよび割り込み要求発生の制御 
				// 9 クロック目の立ち下がりで割り込み要求発生。IICCTL00レジスタのbit3
				// マスタの場合：9 クロック出力後、クロック出力をロウ・レベルにしたままクロック・ストレッチ
				
	ACKE0 = 1;		// アクノリッジを許可。9 クロック期間中にSDAA0 ラインをロウ・レベルにする。IICCTL00レジスタのbit2
	
	IICAMK0 = 0;		// IICA割り込み許可 (MK1Lレジスタの bit4)
	
	IICE0 = 1;		// 動作許可　IICCTL00レジスタのbit7
	
	LREL0 = 1;		// 待機状態 IICCTL00レジスタのbit6
	
//	PM6_bit.no0 = 0;	// P60:出力モード
//	PM6_bit.no1 = 0;        // P61:出力モード
	
	                         // P60 = 1, P61 = 1にするとコマンドが発行されない。
//	P6_bit.no0 = 0;		// P60: 出力ラッチ = 0
//	P6_bit.no1 = 0;         // P61: 出力ラッチ = 0
	
}



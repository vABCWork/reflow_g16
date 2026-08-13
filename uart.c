
#include "iodefine.h"
#include "misratypes.h"

#include "control.h"
#include "temp_cal.h"
#include "timer.h"
#include "uart.h"

// 受信用
volatile uint8_t  rcv_data[64];
volatile uint8_t rcv_over;
volatile uint8_t  rcv_cnt;

volatile uint8_t  rcv_crc_err;
volatile uint16_t rcv_status;

uint16_t rcv_crc_code;

// 送信用
volatile uint8_t sd_data[64];
volatile uint8_t  send_pt;

volatile uint8_t  send_num;



//  UART0 送信バッファ空き割り込み先頭アドレスを、INTST0(0x0012)へ登録
#pragma interrupt INT_uart0_send(vect=INTST0)

// UART0 送信割り込み処理
void INT_uart0_send(void)
{
	SDR00 = sd_data[send_pt];	// データの送信
	
	send_pt++;		// 送信データの位置をインクリメント
	
	if ( send_pt == send_num ) { // 最終データの送信完了
	   	STMK0 = 1;		// UART0 送信の転送完了、バッファ空き割り込みの禁止 (割り込みマスクセット)
		
	}
}



// UART0 受信割り込み処理先頭アドレスを、INTSR0(0x0014)へ登録
#pragma interrupt INT_uart0_rcv(vect=INTSR0)

// UART0 受信割り込み処理
void INT_uart0_rcv(void)
{
	rcv_data[rcv_cnt] = SDR01;	// 受信データの読み出し
	
	rcv_status = SSR01;	// シリアルステータスの読み出し
	
	rcv_cnt++;

 	if ( rcv_cnt == 8 ) {   //  合計 8 byte 受信で、受信完了
		rcv_cnt  = 0;	//  受信バイト数の初期
		rcv_over = 1;   // 受信完了フラグのセット
 	}
	
}


// コマンド受信の対する、コマンド処理とレスポンス作成処理
//
//  0x03 : Kp,Ti　書き込みコマンド
//  0x40 :　モニタデータ読み出しコマンド
//

void comm_cmd(void)
{
      uint8_t fl_err;
      uint16_t receive_cnt;
      
     receive_cnt = 8;	// 全コマンド共通
 
     rcv_crc_code = buf_crc_cal( &rcv_data[0], receive_cnt);  // 全受信データ(8byte)のCRC計算
    
      if ( rcv_crc_code != 0 ) {
           rcv_crc_err = 1;		// CRCエラー
	   rcv_cnt  = 0;	//  受信バイト数の初期
	   return;
      }
      else{
      	    rcv_crc_err = 0;
      }
      
           
     if ( rcv_data[0] == 0x20 ) {   // 読み出しコマンド
	    resp_monitor_read();       // レスポンス作成
      }
      else if ( rcv_data[0] == 0x03 ) {
            control_para_write();
      }
     
	
	send_pt = 0;			// 送信するデータの位置クリア
	
	SDR00 = sd_data[send_pt];	// 最初のデータの送信
	send_pt++;			// 送信データの位置をインクリメント
	
	STMK0 = 0;		// UART0 送信の転送完了、バッファ空き割り込みの許可 (割り込みマスククリア)
}



//
// パラメータ書き込とレスポンス作成
//
// Kp :0.1～25.5
// Ti :0.1～25.5[sec]
//
// 受信データ:
// rcv_data[0]  0x03 :パラメータ書き込みコマンド 
//         [1]  dummy data 0x00
//         [2]  dummy data 0x00
//         [3]  Kp (10倍した値)   Kp=1ならば、10を設定
//         [4]  Ti (10倍した値)   Ti=1[sec]ならば、10を設定
//         [5]  dummy data 0x00
//         [6]  CRC 上位バイト
//         [7]  CRC 下位バイト
//
// 送信データ:
//     sd_data[0] :  0x83 (パラメータ書き込みコマンドのレスポンス)
//     sd_data[1] : dummy 0x00
//     sd_data[2] : CRC 上位バイト
//     sd_data[3] :  CRC 下位バイト   

void control_para_write(void)
{
	uint16_t crc;
			
	pid_kp = rcv_data[3] / 10.0;    // Kp
	pid_i = rcv_data[4] / 10.0;     // I 
	
	
	sd_data[0] = 0x83;
	sd_data[1] = 0x00;

	crc = buf_crc_cal( &sd_data[0], 2);  // 送信データ(2 byte)のCRC計算
	
	sd_data[2] = crc >> 8;	        // CRC上位バイト
	sd_data[3] = crc;		// CRC下位バイト

	send_num = 4;			// 送信バイト数

}


//
// モニタデータ読み出しコマンドのレスポンス作成
// 受信データ: 
//  rcv_data[ ]:
//           0:　0x20 (読み出しコマンド)
//           1: dummy 0
//           2: dummy 0 
//           3: dummy 0
//           4: dummy 0 
//           5: dummy 0
//           6: CRC 上位バイト
//           7: CRC 下位バイト
//
//送信データ :
// sd_data[ ]:
//         0:コマンドに対するレスポンス(0xa0)
//         1:mode_run_stop (run=1,stop=0)
//         2:Step番号
//         3:ソーク経過時間 [sec]
//         4:PV (下位バイト側) (10倍した値 800なら、80.0[℃] )
//         5: :	(上位バイト側)
//         6:SV (下位バイト側)  (10倍した値 800なら、80.0[℃] )
//         7: : (上位バイト側)	               
//         8:出力(操作量) MV 0～100[%]
//         9:比例ゲイン Kp 0.1～25.5 (10倍した値 10なら、1.0)
//        10:積分時間 I 0.1～25.5 (10倍した値 10なら、1.0)
//        11: ダミー(0x00)	
//        12:SLG-1 Ch0温度  (下位バイト側) (10倍した値 800なら、80.0[℃] )
//        13: 	 :          (上位バイト側)
//        14:SLG-1 Ch1温度  (下位バイト側) (10倍した値 800なら、80.0[℃] )
//        15: 	 :          (上位バイト側)
//        16:SLG-1 Ch2温度  (下位バイト側) (未使用)      
//        17: 	 :          (上位バイト側)      
//        18:SLG-1 Ch3温度  (下位バイト側) (10倍した値 250なら、25.0[℃] )     
//        19: 	 :          (上位バイト側)  
//        20:SLG-2 Ch0温度  (下位バイト側) (10倍した値 800なら、80.0[℃] )
//        21: 	 :          (上位バイト側)
//        22:SLG-2 Ch1温度  (下位バイト側) (10倍した値 800なら、80.0[℃] )
//        23: 	 :          (上位バイト側)
//        24:SLG-2 Ch2温度  (下位バイト側) (未使用)      
//        25: 	 :          (上位バイト側)      
//        26:SLG-2 Ch3温度  (下位バイト側) (10倍した値 250なら、25.0[℃] )     
//        27: 	 :          (上位バイト側)  
//        28:SLG-3 Ch0温度  (下位バイト側) (10倍した値 800なら、80.0[℃] )
//        29: 	 :          (上位バイト側)
//        30:SLG-3 Ch1温度  (下位バイト側) (10倍した値 800なら、80.0[℃] )
//        31: 	 :          (上位バイト側)
//        32:SLG-3 Ch2温度  (下位バイト側) (未使用)      
//        33: 	 :          (上位バイト側)      
//        34:SLG-3 Ch3温度  (下位バイト側) (10倍した値 250なら、25.0[℃] )     
//        35: 	 :          (上位バイト側)  
//        36:SLG-4 Ch0温度  (下位バイト側) (10倍した値 800なら、80.0[℃] )
//        37: 	 :          (上位バイト側)
//        38:SLG-4 Ch1温度  (下位バイト側) (10倍した値 800なら、80.0[℃] )
//        39: 	 :          (上位バイト側)
//        40:SLG-4 Ch2温度  (下位バイト側) (未使用)      
//        41: 	 :          (上位バイト側)      
//        42:SLG-4 Ch3温度  (下位バイト側) (10倍した値 250なら、25.0[℃] )     
//        43: 	 :          (上位バイト側)  
//        44: 	CRC 上位バイト
//        45: 	CRC 下位バイト
//
//送信データ数: send_num = 46
//
void  resp_monitor_read(void)
{
	uint8_t i;
	uint8_t pt;
	
	uint16_t pv;
	uint16_t sv;
	
	float32_t  percent_mv;
	
	uint16_t slg_ch0[4];
	uint16_t slg_ch1[4];
	uint16_t slg_ch2[4];
	uint16_t slg_ch3[4];
	
	uint16_t crc;
	
	sd_data[0] = 0xa0;	 	// コマンドに対するレスポンス	
	sd_data[1] = mode_run_stop;	// モード
	sd_data[2] = step_num;		// ステップ番号		
	sd_data[3] = cnt_1_sec;         // ソーク経過時間       
	
	pv = pid_pv_temp * 10.0;	// float32からuintへ変換
	sv = pid_sv_temp * 10.0;
	
	sd_data[4] = pv;
	sd_data[5] = pv >> 8;
	
	sd_data[6] = sv;
	sd_data[7] = sv >> 8;
	
	percent_mv = (pid_mv * 100.0);
	
	sd_data[8] = percent_mv;
	
	sd_data[9] = (pid_kp * 10.0);
	sd_data[10] = (pid_i * 10.0);
	
	sd_data[11] = 0x00;
	
	for ( i = 0;  i < 4; i++ ) {
		
	  slg_ch0[i] = slg_ch0_temp[i] * 10.0;
	  slg_ch1[i] = slg_ch1_temp[i] * 10.0;
	  slg_ch2[i] = 0;
	  slg_ch3[i] = slg_ch3_temp[i] * 10.0;
	  
	}
	
	
	for ( i = 0;  i < 4; i++ ) {
	   pt = i * 8 + 12;
		
	   sd_data[pt]     = slg_ch0[i];	     // ch0 温度 (下位バイト側)
	   sd_data[pt + 1] = slg_ch0[i] >> 8;   //  :   　　(上位バイト側)
	
	   sd_data[pt + 2] = slg_ch1[i];        // ch1 温度 (下位バイト側) 
	   sd_data[pt + 3] = slg_ch1[i] >> 8;   //   : (上位バイト側)
	
	   sd_data[pt + 4] = slg_ch2[i];        // ch2 未使用
	   sd_data[pt + 5] = slg_ch2[i]>> 8;    //     未使用
	
	   sd_data[pt + 6] = slg_ch3[i];        // ch3 温度 (下位バイト側)
	   sd_data[pt + 7] = slg_ch3[i]>> 8;    //   :   　  (上位バイト側)
	
	}
	
	crc = buf_crc_cal( &sd_data[0], 44);  // 送信データ(44 byte)のCRC計算
	
	sd_data[44] = crc >> 8;		// CRC 上位バイト
	sd_data[45] = crc;		// CRC 下位バイト	
	
	send_num = 46;			// 送信データ数
	
}



// CRCの計算 
// buf[size]のCRCコードを作成
//
// 入力:
//    *buf: buf[size]先頭アドレス
//    size:データ数
// 
//  CRC-16 CCITT:
//  多項式: X^16 + X^12 + X^5 + 1　
//  初期値: 0xffff
//  MSBファースト
//  非反転出力
// 
// 参考:「CC-RX コンパイラ　ユーザズマニュアル」( R20UT3248JJ0113 Rev.1.13 ) 
//        p251 のコードが元
//        

uint16_t buf_crc_cal( volatile uint8_t *buf, uint16_t size)
{
    uint16_t crc;

    uint16_t i;

    crc = 0xffff;

    for (i = 0; i < size; i++)
    {
        crc = (uint16_t)((crc >> 8) | ((uint16_t)((uint32_t)crc << 8)));

        crc = (uint16_t)(crc ^ buf[i]);
        crc = (uint16_t)(crc ^ (uint16_t)((crc & 0xff) >> 4));
        crc = (uint16_t)(crc ^ (uint16_t)((crc << 8) << 4));
        crc = (uint16_t)(crc ^ (((crc & 0xff) << 4) << 1));
    }

    return crc;
}



//
//  UART0 の初期化 ( 8bit,1Stop,パリティ無し )
//
//
//  シリアル・アレイ・ユニット0 :チャンネル0 : UART0 送信(TXD0)(P00) (パソコンモニタソフト用)　
//　　　　　　　　　　　　　　　:チャンネル1 : UART0 受信(RXD0)(P01) (パソコンモニタソフト用)　
//　				:チャンネル2 : UART1 送信(TXD1)(P04) (未使用)　
//				:チャンネル3 : UART1 受信(RXD1)(P03) (未使用)
//
// シリアル・モード・レジスタ(SMRmn):  (m = Unit, n = ch)
//         b15   b14  b13 b12 b11 b10  b9  b8    b7  b6   b5  b4 b3  b2    b1    b0
// SMRmn: CKSmn CCSmn  0   0    0   0   0  STSmn  0  SISmn 1  0  0  MDmn2 MDmn1  MDmn0 
//
// シリアル通信動作設定レジスタ（SCRmn）
//         b15   b14  b13   b12    b11  b10     b9       b8       b7   b6   b5     b4      b3   b2    b1     b0
// SCRmn: TXEmn RXEmn DAPmm CKPmn   0   EOCmn  PTCmn1  PTCmn0   DIRmn  0   SLCmn1  SLCmn0  0    1   DLSmn1 DLSmn0 
//
// シリアル・データ・レジスタmn（SDRmn）
//         b15   b14   b13    b12   b11   b10     b9     b8    b7   b6   b5     b4      b3   b2    b1     b0
// SDRmn: <-ボーレート用(fMCK の分周設定レジスタ)-->     0    <---        送受信バッファ・レジスタ     --->
//
//・ボーレート = fMCK / ( 2 * (SDR[15:9] + 1) ) 
//
// 例1: ボーレート 1[Mbps],  fMCK(UART動作クロック) = 16[MHz]
// ボーレート
//    = 16[MHz] / ( 2 * ( 7 + 1 ) )
//    = 16000000 / 16
//    = 1 [Mbps]
//   SDR[15:9] = 7= 0x07 = 0000 0111 
// 
// SDRへの設定は、0000 1110 0000 0000 (=0x0e00)
//
// 例2: ボーレート 2[Mbps],  fMCK(UART動作クロック) = 16[MHz]
// ボーレート
//    = 16[MHz] / ( 2 * ( 3 + 1 ) )
//    = 16000000 / 8
//    = 2 [Mbps]
//   SDR[15:9] = 3= 0x03 = 0000 0011 
// 
// SDRへの設定は、0000 0110 0000 0000 (=0x0600)
//
//
// 例3: ボーレート 4[Mbps],  fMCK(UART動作クロック) = 16[MHz]
// ボーレート
//    = 16[MHz] / ( 2 * ( 1 + 1 ) )
//    = 16000000 / 4
//    = 4 [Mbps]
//   SDR[15:9] = 1= 0x01 = 0000 0001 
//
// ***シリアル・データ・レジスタmn（SDRmn）SDRmn[15:9]＝（0000000B, 0000001B）は設定禁止です。***
// (「13.6.3 ボー・レートの算出」より )
//
//
// 例5: ボーレート 38.4[Kbps],  fMCK(UART動作クロック) = 8[MHz]
// ボーレート
//    = 8[MHz] / ( 2 * ( 103 + 1 ) )
//    = 8000000 / 208
//    = 38462 [bps]
//   SDR[15:9] = 103 = 0x67 = 0110 0111 
// 
// SDRへの設定は、1100 1110 0000 0000 (=0xce00)
//
void uart_0_ini(void)
{
	SAU0EN = 1;		// シリアル・アレイ・ユニット0 へのクロック供給　(周辺イネーブル・レジスタ0（PER0）のbit2=1)

	SPS0 = 0x0000;		// シリアル・アレイ・ユニット0 動作クロック(fMCK) 設定 ( CK00=16[MHz],CK01=16[MHz]  at fclk=16[MHz] )
			
				
	SMR00 = 0x0023;         // UART0 送信側(TXD0) = (シリアル・アレイ・ユニット0: チャンネル0 )の設定
				// CKS00 = 0 : fMCK=CK00
				// CCS00 = 0 : 転送クロックは、fMCKの分周クロック。分周はSDR00[15:9]で指定
				// STS00 = 0 : スタートトリガ要因 = ソフトウェアトリガ(UART送信)
				// SIS00 = 0 : UART受信データのレベル反転 = 無し
				// MD002 = 0, MD001 = 1 :UARTモード
				// MD000 = 1 : チャンネル2の割り込み要因 = バッファ空き割り込み
				
	SCR00 = 0x8097;         // UART0 送信(TXD0) 通信フォーマットの設定
				//  8bit,1-Stop,パリティ無し
				//  TXE00=1, RXE00=0 :	送信のみ行う
				//  DAP00=0, CKP00=0 : UARTモード時の設定
				//  EOC00=0 :UART 送信時の設定
				//  PTC001=0,PTC000=0 :パリティなし
				//  DIR00=1 :UARTモードでのデータ転送順番=LSBファースト
				//  SLC001=0,SLC000=1 : 1 Stop ビット
				//  DLS001=1, DLS000=1 : 8 bitデータ
	
	SDR00 =	0x0e00;		// ボーレート設定 1[Mbps]

	
	SOL0 = 0x0000;		// 送信データ レベル反転なし
	SO0 =  0x0f0f;		// 初期出力レベル High
	SOE0 = 0x0001;		// ch0の出力許可
	
			
	SMR01 = 0x0122;         // UART0 受信側(RXD0) = (シリアル・アレイ・ユニット0: チャンネル1 )の設定
				// CKS01 = 0 : fMCK=CK00
				// CCS01 = 0 : 転送クロックは、fMCKの分周クロック。分周はSDR01[15:9]で指定
				// STS01 = 1 : スタートトリガ要因 = RxD1端子の有効エッジ(UART受信)
				// SIS01 = 0 : 立ち下がりエッジをスタート・ビットとして検出(UART受信データのレベル反転 = 無し)
				// MD012 = 0, MD011 = 1 :UARTモード
				// MD010 = 0 : チャンネル3の割り込み要因 = 転送完了割り込み
				
	SCR01 = 0x4097;         // UART0 受信信(RXD0) 通信フォーマットの設定
				//  8bit,1-Stop,パリティ無し
				//  TXE01=1, RXE01=1 :	受信のみ行う
				//  DAP01=0, CKP01=0 : UARTモード時の設定
				//  EOC01=0 :エラー割り込みINTSREx の発生を禁止する（INTSRx が発生する）
				//  PTC011=0,PTC010=0 :パリティなし
				//  DIR01=1 :UARTモードでのデータ転送順番=LSBファースト
				//  SLC011=0,SLC010=1 : 1 Stop ビット
				//  DLS011=1, DLS010=1 : 8 bitデータ
	
	SDR01 =	0x0e00;		// ボーレート設定 1[Mbps]
	
	NFEN0 = 0x01;		// RXD0端子のノイズフィルタ ON
	
	
	p00_txd0_p01_rxd0();    //  P00 = TxD0, P01 = RxD0とする処理

	
	SRPR00 = 1;		// RXD0受信割り込みレベル = 1 (レベル0～3 :0が最高)
	SRPR10 = 0;
	SRMK0 = 0;		// RXD0受信割り込み許可 (割り込みマスククリア)
	
		
		
	STPR00 = 1;		// TXD0送信割り込みレベル = 1 (レベル0～3 :0が最高)
	STPR10 = 0;
	
	
	SS0 = SS0 | 0x0003;	// 送信 TXD0(ユニット0: チャンネル0)、受信 RXD0(ユニット0: チャンネル1)許可 
	
}




//  UART0 端子設定
//   P00 = TXD0, P01 = RxD0とする処理
//
// 1) P00 = TxD0
//   PIOR (周辺I/O リダイレクション・レジスタ):   PIOR2 bit0 = 0,  PIOR2 bit1 = 0 (デフォルト)
//   POM (ポート出力モード・レジスタ):  POM0 bit0 = 0  (通常出力モード CMOS出力)
//   PMC (ポート・モード・コントロール・レジスタ): x = don't care
//   PM (ポート・モード・レジスタ) : PM0 bit0= 0 (出力モード（出力バッファ・オン） )
//   P (ポート・レジスタ) : P0 bit0 = 1 (ハイ・レベルを出力)
//   TSSEL(タッチ端子機能選択レジスタ) : x = don't care
//
// 2) P01 = RxD0
//   PIOR (周辺I/O リダイレクション・レジスタ):  PIOR2 bit0 = 0,  PIOR2 bit1 = 0 (デフォルト)
//   POM (ポート出力モード・レジスタ):  POM0 bit1 :x = don't care
//   PMC (ポート・モード・コントロール・レジスタ): PMC0 bit1 = 0 (デジタル入出力（アナログ入力以外の兼用機能）)
//   PM (ポート・モード・レジスタ) : PM0 bit1 = 1  (入力モード（出力バッファ・オフ）)
//   P (ポート・レジスタ) : P0 bit１ = 1 x = don't care
//   TSSEL(タッチ端子機能選択レジスタ) : TSSEL0 bit0 = 0 (タッチ端子機能以外（兼用機能）として使用)
//
//   資料: 「RL78/G16 ユーザーズマニュアル ハードウェア編」( R01UH0980JJ0110 Rev.1.10 )
//        「4.5.3 使用するポート機能および兼用機能のレジスタ設定例」より
//

void p00_txd0_p01_rxd0(void)
{
	
	POM0_bit.no0 = 0;       // P00は、通常出力モード (CMOS出力)能）
	PM0_bit.no0 = 0;	// P00は、出力モード（出力バッファ・オン)
	P0_bit.no0 = 1;		// 1 (ハイ・レベルを出力)
	
	
	PMC0_bit.no1 = 0;	// P01は、デジタル入出力（アナログ入力以外の兼用機能）
	PM0_bit.no1 = 1;	// P01は、入力モード（出力バッファ・オフ）
	
	TSSEL0_bit.no1 = 0;	// P01は、 タッチ端子機能以外（兼用機能）として使用

	
}

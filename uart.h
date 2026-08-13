
extern volatile uint8_t rcv_over;

void comm_cmd(void);

void  resp_monitor_read(void);
void control_para_write(void);

uint16_t buf_crc_cal(volatile uint8_t *buf, uint16_t size);

void uart_0_ini(void);
void p00_txd0_p01_rxd0(void);


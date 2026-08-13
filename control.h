
#define TEMP_RANGE 200.0

extern  uint8_t  mode_run_stop;
extern  uint8_t   pre_mode_run_stop;	
extern  uint8_t	  step_num;

extern float32_t  pid_pv_temp;    
extern float32_t  pre_pid_pv_temp;    
extern float32_t  pid_sv_temp;

extern float32_t  pid_kp;
extern float32_t  pid_i;
extern	float32_t   pid_mv;

void pid_para_ini(void);

void step1_proc(void);
void step2_proc(void);
void step3_proc(void);
void step4_proc(void);
void pid_control(void);

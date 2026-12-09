//############################################################
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//版权所有，盗版必究
//EtherCAT从站学习板
//Author：廷华电子设计
//淘宝店铺: https://shop461235811.taobao.com/
//我的博客：https://blog.csdn.net/zhandouhu/article/category/9455918
//############################################################

#include <stdio.h>
#include <string.h>
#include "stm32f4xx_tim.h"
#include "stm32f4xx.h"
#include "./Bsp/led/bsp_led.h" 
#include "./Bsp/usart/bsp_debug_usart.h"
#include "./Bsp/systick/bsp_SysTick.h"
#include "./Bsp/key/bsp_key.h"
#include "netconf.h"
#include "LAN8742A.h"



#include "osal.h"
#include "ethercattype.h"
#include "nicdrv.h"
#include "ethercatbase.h"
#include "ethercatmain.h"
#include "ethercatdc.h"
#include "ethercatcoe.h"
#include "ethercatfoe.h"
#include "ethercatconfig.h"
#include "ethercatprint.h"

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
extern __IO uint8_t EthLinkStatus;
__IO uint32_t LocalTime = 0; /* this variable is used to create a time reference incremented by 10ms */

__IO uint32_t pdoTimeFlag = 0;

/* Private function prototypes -----------------------------------------------*/
static void TIM3_Config(uint16_t period,uint16_t prescaler);
/* Private functions ---------------------------------------------------------*/

/* Use the PREOP probe when connecting a servo drive. */
#define SOEM_PREOP_PROBE 1
#define SOEM_ZERO_PDO_TEST 1

#define EC_TIMEOUTMON 500
#define SYNC0TIME 8000

//#define TRUE                1
//#define FALSE               0

extern int ec_slavecount;

//char IOmap[4096];
char IOmap[1024];

int dorun = 0;
int DCdiff;


int expectedWKC;
boolean needlf;
volatile int wkc;
boolean inOP;
uint8 currentgroup = 0;

uint64_t sss = 1000000000000000000L;
uint64_t dc_ref = 0;
//long long app_time_base = 0;
uint64_t app_time = 0;
uint32 app_time_last = 0;
int32 pll_limit = SYNC0TIME / 1000;;
float pll_p = 0.005;
float pll_i = 0.01;
double pll_isum = 0.0;
double periodfp = (double) SYNC0TIME * 0.000000001;

uint64 app_time_base = 0;
uint64 ref_time_base = 0;
uint64 sync_start_time = 0;
int64 app_time_offset = 0;

uint64_t ref, now;
int32 dc_time_valid = 1;
uint32 dc_time = 0;
uint32 dc_time_last = 0;
int32 pll_err = 0;
int32 pll_out = 0;

extern int8_t ethernetif_init(void);
int oloop, iloop;

void ecat_app(void){
	//unsigned int wkc;
//	static unsigned int i,j;	
//	i++;
	//拨码开关数据传给从站		
	
		ec_send_processdata();	
		ec_pdo_outframe();
		wkc = ec_receive_processdata(EC_TIMEOUTRET);
	
}


void simpletest(char *ifname)
{
	int i, j, wkc_count, chk, slc;
	int cnt = 1;
	needlf = FALSE;
	inOP = FALSE;
	int64 cycletime;
	
	printf("Starting simple test\n \r");
   
	/* initialise SOEM, bind socket to ifname */
	if (ec_init(ifname)){   
		printf("ec_init on %s succeeded.\n \r",ifname);		 
		
		/* find and auto-config slaves */
		if ( ec_config_init(TRUE) > 0 ){
			printf("%d slaves found and configured.\n \r",ec_slavecount);
			ec_configdc(); //DC时钟配置
//			ec_dcsync0(1, TRUE, SYNC0TIME, 250000); // SYNC0 on slave 1 
			
			dorun = 0;
			ec_set_pdo_queue(ec_config_map(&IOmap),3);
			printf("Slaves mapped, state to SAFE_OP.\n \r");
			/* wait for all slaves to reach SAFE_OP state */
			ec_statecheck(0, EC_STATE_SAFE_OP,  EC_TIMEOUTSTATE * 4);
			
			/* read indevidual slave state and store in ec_slave[] */
			ec_readstate();
			for(cnt = 1; cnt <= ec_slavecount ; cnt++){
				printf("Slave:%d Name:%s Output size:%3dbits Input size:%3dbits State:%2d delay:%d.%d\n \r",
					cnt, ec_slave[cnt].name, ec_slave[cnt].Obits, ec_slave[cnt].Ibits,
					ec_slave[cnt].state, (int)ec_slave[cnt].pdelay, ec_slave[cnt].hasdc);
			}
			
			oloop = ec_slave[0].Obytes;//主站传给从站的字节数，对于SSC-IO：2
			if ((oloop == 0) && (ec_slave[0].Obits > 0)) oloop = 1;
			if (oloop > 8) oloop = 8;
			
			iloop = ec_slave[0].Ibytes;//从站传给主站的字节数，对于SSC-IO：6		
			if ((iloop == 0) && (ec_slave[0].Ibits > 0)) iloop = 1;
			if (iloop > 8) iloop = 8;
			
			printf("oloop:%d iloop:%d\n\r",oloop,iloop);
			
			printf("segments : %d : %d %d %d %d\n \r",ec_group[0].nsegments ,ec_group[0].IOsegment[0],ec_group[0].IOsegment[1],ec_group[0].IOsegment[2],ec_group[0].IOsegment[3]);
			printf("Request operational state for all slaves\n \r");
			expectedWKC = (ec_group[0].outputsWKC * 2) + ec_group[0].inputsWKC;
			printf("Calculated workcounter %d\n \r", expectedWKC);
			ec_slave[0].state = EC_STATE_OPERATIONAL;
			/* send one valid process data to make outputs in slaves happy*/
			ec_send_processdata();
			ec_receive_processdata(EC_TIMEOUTRET);
			/* request OP state for all slaves */
			ec_writestate(0);
			chk = 40;
			/* wait for all slaves to reach OP state */
			do{
				ec_receive_processdata(EC_TIMEOUTRET);
				ec_statecheck(0, EC_STATE_OPERATIONAL, 50000);
			}
			//while (chk-- && (ec_slave[0].state != EC_STATE_OPERATIONAL));
			while ( (ec_slave[0].state != EC_STATE_OPERATIONAL));
			
			if (ec_slave[0].state == EC_STATE_OPERATIONAL ){
				int pos = 0;
				int len = 0;
				printf("Operational state reached for all slaves.\n \r");
				wkc_count = 0;
				inOP = TRUE;
				/* cyclic loop */
			}else{
				printf("Not all slaves reached operational state.\n \r");
				ec_readstate();
				for(i = 1; i<=ec_slavecount ; i++){
					if(ec_slave[i].state != EC_STATE_OPERATIONAL){
						printf("Slave %d State=0x%2.2x StatusCode=0x%4.4x : %s\n \r",
							i, ec_slave[i].state, ec_slave[i].ALstatuscode, ec_ALstatuscode2string(ec_slave[i].ALstatuscode));
					}
				}
				printf("\nRequest init state for all slaves\n \r");
				ec_slave[0].state = EC_STATE_INIT;
				/* request INIT state for all slaves */
				ec_writestate(0);
				printf("End simple test, close socket\n \r");
        /* stop SOEM, close socket */
        ec_close();
			}           
		}else{
			printf("No slaves found!\n \r");
		}
	}else{
		printf("No socket connection on %s\nExcecute as root\n \r",ifname);
	}  
	 dorun = 1;
	 cycletime = SYNC0TIME * 1000;
	 i=0;
		while(1){

		void *ptr ;
		if (dorun>0){
			if(pdoTimeFlag == 1){
				i++;
				pdoTimeFlag = 0;
				ecat_app();
				if(wkc >= expectedWKC){ 
					printf("Processdata cycle %4d, WKC %d , O:", i, wkc);
					for(j = 0 ; j < oloop; j++){
						printf(" %2.2x", *(ec_slave[1].outputs + j));
					}
					printf(" I:");                  
					for(j = 0 ; j < iloop; j++){
						printf(" %2.2x", *(ec_slave[1].inputs + j));
						if(j==0){
						//从站拨码开关数据传给主站
						if((*(ec_slave[1].inputs + j))&0x01){LED0(ON);}
						else {LED0(OFF);}
						if((*(ec_slave[1].inputs + j))&0x02){LED1(ON);}
						else {LED1(OFF);}
						if((*(ec_slave[1].inputs + j))&0x04){LED2(ON);}
						else {LED2(OFF);}
						if((*(ec_slave[1].inputs + j))&0x08){LED3(ON);}
						else {LED3(OFF);}
						if((*(ec_slave[1].inputs + j))&0x10){LED4(ON);}
						else {LED4(OFF);}
						if((*(ec_slave[1].inputs + j))&0x20){LED5(ON);}
						else {LED5(OFF);}
						if((*(ec_slave[1].inputs + j))&0x40){LED6(ON);}
						else {LED6(OFF);}
						if((*(ec_slave[1].inputs + j))&0x80){LED7(ON);}
						else {LED7(OFF);}
						}
					}
					printf("\r\n");
						ec_slave[1].outputs[0] = (SWITCH_8<<7)+(SWITCH_7<<6)+(SWITCH_6<<5)+(SWITCH_5<<4)+(SWITCH_4<<3)+(SWITCH_3<<2)+(SWITCH_2<<1)+(SWITCH_1);//i;//first byte  LED0-LED7
				ec_slave[1].outputs[1] = 0x00;	
				}
			}
					
		//osal_usleep(5000);		
		}

		else{
			printf("\nRequest init state for all slaves\n \r");
			ec_slave[0].state = EC_STATE_INIT;
			/* request INIT state for all slaves */
			ec_writestate(0);
			printf("End simple test, close socket\n \r");
			/* stop SOEM, close socket */
			ec_close();
		}
	}	
	
}   
   


/**
  * @brief  主函数
  * @param  无
  * @retval 无
  */
#if SOEM_PREOP_PROBE
static int read_probe_sdo(uint16 slave, uint16 index, uint8 subindex, int width, uint32 *decoded)
{
    uint8 data[4] = {0};
    uint32 value = 0;
    int size = width;
    int result = ec_SDOread(slave, index, subindex, (boolean)FALSE, &size, data, EC_TIMEOUTRXM);
    int i;

    if (result <= 0 || size != width)
    {
        printf("SDO %04X:%02X failed (WKC=%d, bytes=%d, expected=%d)\r\n",
               (unsigned)index, (unsigned)subindex, result, size, width);
        return -1;
    }

    for (i = 0; i < size; i++)
        value |= (uint32)data[i] << (8 * i);

    printf("SDO %04X:%02X = 0x%0*lX\r\n",
           (unsigned)index, (unsigned)subindex, width * 2, (unsigned long)value);

    *decoded = value;
    return 0;
}

static int read_probe_pdo_mapping(uint16 slave, uint16 mapping,
                                  const uint32 *expected, unsigned expected_count)
{
    uint32 count;
    uint32 entry;
    unsigned subindex;
    unsigned total_bits = 0;

    if (read_probe_sdo(slave, mapping, 0, 1, &count) < 0)
        return -1;

    if (expected != NULL && count != expected_count)
    {
        printf("PDO 0x%04X requires %u entries for the zero-output test\r\n",
               (unsigned)mapping, expected_count);
        return -1;
    }

    for (subindex = 1; subindex <= count; subindex++)
    {
        unsigned bits;

        if (read_probe_sdo(slave, mapping, (uint8)subindex, 4, &entry) < 0)
            return -1;

        if (expected != NULL && entry != expected[subindex - 1U])
        {
            printf("PDO 0x%04X:%02X differs from the zero-output test layout\r\n",
                   (unsigned)mapping, subindex);
            return -1;
        }

        bits = (unsigned)(entry & 0xFFU);
        printf("  field %u: 0x%04X:%02X, %u bits, bit offset %u\r\n",
               subindex, (unsigned)(entry >> 16), (unsigned)((entry >> 8) & 0xFFU),
               bits, total_bits);
        total_bits += bits;
    }

    printf("PDO 0x%04X total: %u bits (%u bytes rounded up)\r\n",
           (unsigned)mapping, total_bits, (total_bits + 7U) / 8U);
    return 0;
}

#if SOEM_ZERO_PDO_TEST
#define PDO_TEST_BYTES 12U
#define PDO_TEST_MODE_OFFSET 10U
#define PDO_TEST_CSV_MODE 9U
#define PDO_TEST_COMBINED_MODULE_ID 0x00119800U
#define PDO_TEST_PERIOD_US 2000U
#define PDO_TEST_SECOND_US 1000000U
#define PDO_TEST_DURATION_US (30U * PDO_TEST_SECOND_US)
#define PDO_TEST_TIMEOUT_US 1000

typedef struct
{
    unsigned status_word;
    int32 actual_position;
    int32 actual_velocity;
    unsigned mode_display;
} PdoTestFeedback;

static int select_combined_pdo(uint16 slave)
{
    uint32 module_count;
    uint32 module_id = htoel(PDO_TEST_COMBINED_MODULE_ID);
    int result;

    if (read_probe_sdo(slave, 0xF030, 0, 1, &module_count) < 0)
        return -1;
    if (module_count != 1U)
    {
        printf("Combined PDO test requires one configured module\r\n");
        return -1;
    }

    result = ec_SDOwrite(slave, 0xF030, 1, (boolean)FALSE, sizeof(module_id), &module_id, EC_TIMEOUTRXM);
    printf("SDO F030:01 select 0x%08lX WKC=%d\r\n",
           (unsigned long)PDO_TEST_COMBINED_MODULE_ID, result);
    if (result <= 0)
        return -1;

    if (read_probe_sdo(slave, 0xF030, 1, 4, &module_id) < 0 || module_id != PDO_TEST_COMBINED_MODULE_ID)
    {
        printf("Combined module readback failed\r\n");
        return -1;
    }
    return 0;
}

static int exchange_zero_pdo(uint16 slave)
{
    uint8 *outputs = ec_slave[slave].outputs;

    /* Only the mode byte is nonzero. Keep the drive disabled on every frame. */
    memset(outputs, 0, PDO_TEST_BYTES);
    outputs[PDO_TEST_MODE_OFFSET] = PDO_TEST_CSV_MODE;
    if (ec_send_processdata() <= 0)
        return EC_NOFRAME;
    return ec_receive_processdata(PDO_TEST_TIMEOUT_US);
}

static uint32 wait_pdo_slot(uint32 deadline, const char **pending)
{
    uint32 now;

    while ((int32)((now = (uint32)osal_getSysTime_us()) - deadline) < 0)
    {
        if (**pending != '\0' && USART_GetFlagStatus(DEBUG_USART, USART_FLAG_TXE) == SET)
        {
            USART_SendData(DEBUG_USART, (uint8)**pending);
            (*pending)++;
        }
    }
    return now;
}

static int32 decode_pdo_int32(const uint8 *bytes)
{
    return (int32)((uint32)bytes[0] | ((uint32)bytes[1] << 8) |
                   ((uint32)bytes[2] << 16) | ((uint32)bytes[3] << 24));
}

static void decode_pdo_feedback(const uint8 *input, PdoTestFeedback *feedback)
{
    feedback->status_word = (unsigned)input[0] | ((unsigned)input[1] << 8);
    feedback->actual_position = decode_pdo_int32(input + 2);
    feedback->actual_velocity = decode_pdo_int32(input + 6);
    feedback->mode_display = input[PDO_TEST_MODE_OFFSET];
}

static int read_pdo_test_state(uint16 slave)
{
    uint16 status[3] = {0};
    int result = ec_FPRD(ec_slave[slave].configadr, ECT_REG_ALSTAT,
                         sizeof(status), status, 500);

    if (result != 1)
        return -1;
    ec_slave[slave].ALstatuscode = etohs(status[2]);
    return (int)etohs(status[0]);
}

static void run_zero_pdo_test(uint16 slave)
{
    char report[224];
    const char *pending = "";
    uint32 deadline, started, now, previous, last_report, interval, max_gap = 0;
    unsigned cycles = 0, timeouts = 0, bad_wkc = 0, missed_slots = 0;
    PdoTestFeedback feedback = {0};
    int state, result, expected_wkc, safeop_ok = 0;
    int size = ec_config_map(IOmap);
    unsigned frame;

    printf("IOmap=%d, master outputs=%lu bytes, inputs=%lu bytes\r\n",
           size, (unsigned long)ec_slave[slave].Obytes, (unsigned long)ec_slave[slave].Ibytes);
    if (size != 2 * (int)PDO_TEST_BYTES || ec_slave[slave].Obytes != PDO_TEST_BYTES ||
        ec_slave[slave].Ibytes != PDO_TEST_BYTES || ec_slave[slave].outputs == NULL ||
        ec_slave[slave].inputs == NULL)
    {
        printf("Zero-output PDO test stopped: unexpected IOmap\r\n");
        return;
    }

    expected_wkc = 2 * ec_group[0].outputsWKC + ec_group[0].inputsWKC;
    if (expected_wkc <= 0 || ec_statecheck(slave, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE) != EC_STATE_SAFE_OP ||
        read_pdo_test_state(slave) != EC_STATE_SAFE_OP)
    {
        printf("SAFEOP failed: state=0x%02X AL=0x%04X expected WKC=%d\r\n",
               (unsigned)ec_slave[slave].state, (unsigned)ec_slave[slave].ALstatuscode, expected_wkc);
        return;
    }

    printf("SAFEOP: CSV mode request, control word=0, target velocity=0\r\n");
    deadline = (uint32)osal_getSysTime_us();
    for (frame = 0; frame < PDO_TEST_SECOND_US / PDO_TEST_PERIOD_US; frame++)
    {
        now = wait_pdo_slot(deadline, &pending);
        deadline = now + PDO_TEST_PERIOD_US;
        result = exchange_zero_pdo(slave);
        if (result > 0)
        {
            safeop_ok++;
            decode_pdo_feedback(ec_slave[slave].inputs, &feedback);
        }
    }
    state = read_pdo_test_state(slave);
    if (safeop_ok == 0 || state != EC_STATE_SAFE_OP)
    {
        printf("SAFEOP PDO failed: received=%d state=%d AL=0x%04X\r\n",
               safeop_ok, state, (unsigned)ec_slave[slave].ALstatuscode);
        return;
    }

    snprintf(report, sizeof(report), "SAFEOP PDO replies=%d SW=0x%04X pos=%ld vel=%ld, requesting OP\r\n",
             safeop_ok, feedback.status_word, (long)feedback.actual_position, (long)feedback.actual_velocity);
    pending = report;
    /* A valid zero-output frame must precede the request for EtherCAT OP. */
    now = wait_pdo_slot(deadline, &pending);
    if (exchange_zero_pdo(slave) <= 0)
    {
        printf("%sNo PDO reply immediately before OP request\r\n", pending);
        return;
    }
    result = ec_FPWRw(ec_slave[slave].configadr, ECT_REG_ALCTL, htoes(EC_STATE_OPERATIONAL), 500);
    deadline = now + PDO_TEST_PERIOD_US;
    state = EC_STATE_SAFE_OP;
    for (frame = 0; result == 1 && frame < PDO_TEST_SECOND_US / PDO_TEST_PERIOD_US; frame++)
    {
        now = wait_pdo_slot(deadline, &pending);
        deadline = now + PDO_TEST_PERIOD_US;
        exchange_zero_pdo(slave);
        state = read_pdo_test_state(slave);
        if (state == EC_STATE_OPERATIONAL || (state >= 0 && (state & EC_STATE_ERROR)))
            break;
    }
    if (state != EC_STATE_OPERATIONAL)
    {
        printf("%sOP failed: request WKC=%d state=%d AL=0x%04X\r\n",
               pending, result, state, (unsigned)ec_slave[slave].ALstatuscode);
        pending = "";
    }
    else
    {
        previous = now;
        started = deadline;
        last_report = started;
        while (1)
        {
            now = wait_pdo_slot(deadline, &pending);
            if (now - started >= PDO_TEST_DURATION_US)
                break;

            missed_slots += (now - deadline) / PDO_TEST_PERIOD_US;
            deadline += (((now - deadline) / PDO_TEST_PERIOD_US) + 1U) * PDO_TEST_PERIOD_US;
            interval = now - previous;
            previous = now;
            if (interval > max_gap)
                max_gap = interval;

            result = exchange_zero_pdo(slave);
            cycles++;
            if (result == expected_wkc)
            {
                decode_pdo_feedback(ec_slave[slave].inputs, &feedback);
            }
            else if (result < 0)
                timeouts++;
            else
                bad_wkc++;

            if (now - last_report >= PDO_TEST_SECOND_US)
            {
                state = read_pdo_test_state(slave);
                last_report = now;
                if (state != EC_STATE_OPERATIONAL)
                    break;
                /* Drain USART between slots so a report never blocks PDO traffic. */
                snprintf(report, sizeof(report),
                         "OP PDO cycles=%u WKC=%d/%d timeout=%u bad=%u missed=%u max_gap_us=%lu SW=0x%04X pos=%ld vel=%ld mode=%u\r\n",
                         cycles, result, expected_wkc, timeouts, bad_wkc, missed_slots,
                         (unsigned long)max_gap, feedback.status_word, (long)feedback.actual_position,
                         (long)feedback.actual_velocity, feedback.mode_display);
                pending = report;
            }
        }
    }

    if (state == EC_STATE_OPERATIONAL)
        state = read_pdo_test_state(slave);
    result = ec_FPWRw(ec_slave[slave].configadr, ECT_REG_ALCTL, htoes(EC_STATE_SAFE_OP), 500);
    result = result == 1 ? ec_statecheck(slave, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE) : -1;
    printf("%sPDO test %s: cycles=%u timeout=%u bad=%u missed=%u max_gap_us=%lu last_state=%d final_state=%d mode=%u AL=0x%04X\r\n",
           pending, cycles > 0 && state == EC_STATE_OPERATIONAL && result == EC_STATE_SAFE_OP &&
           timeouts == 0 && bad_wkc == 0 && missed_slots == 0 ? "PASS" : "FAIL",
           cycles, timeouts, bad_wkc, missed_slots, (unsigned long)max_gap, state, result,
           feedback.mode_display, (unsigned)ec_slave[slave].ALstatuscode);
}
#endif

static void probe_slave_preop(char *ifname)
{
    static const uint16 pdo_assignments[] = {0x1C12, 0x1C13};
#if SOEM_ZERO_PDO_TEST
    static const uint16 expected_maps[] = {0x1600, 0x1A00};
    static const uint32 expected_entries[][5] = {
        {0x60400010U, 0x607A0020U, 0x60FF0020U, 0x60600008U, 0x00000008U},
        {0x60410010U, 0x60640020U, 0x606C0020U, 0x60610008U, 0x00000008U}
    };
#endif
    const uint16 slave = 1;
    int count;
    int i;
    unsigned subindex;
    uint32 assignment_count;
    uint32 value;

    printf("SOEM PREOP probe\r\n");
    if (!ec_init(ifname))
    {
        printf("EtherCAT initialization failed\r\n");
        return;
    }

    count = ec_config_init(FALSE);
    printf("Detected slaves: %d\r\n", ec_slavecount);
    if (count <= 0 || ec_slavecount != 1)
    {
        printf("Connect exactly one slave (scan result=%d)\r\n", count);
        return;
    }

    if (ec_statecheck(slave, EC_STATE_PRE_OP, EC_TIMEOUTSTATE) != EC_STATE_PRE_OP)
    {
        uint16 al_control = 0;
        uint16 al_status[3] = {0};
        uint16 address = ec_slave[slave].configadr;
        int control_wkc = ec_FPRD(address, ECT_REG_ALCTL, sizeof(al_control), &al_control, EC_TIMEOUTRET3);
        int status_wkc = ec_FPRD(address, ECT_REG_ALSTAT, sizeof(al_status), al_status, EC_TIMEOUTRET3);

        printf("PREOP timeout: AL Control=0x%04X (WKC=%d), AL Status=0x%04X, AL Code=0x%04X (WKC=%d)\r\n",
               (unsigned)etohs(al_control), control_wkc, (unsigned)etohs(al_status[0]),
               (unsigned)etohs(al_status[2]), status_wkc);
        return;
    }

    printf("Slave 1: %s, PREOP\r\n", ec_slave[slave].name);
    for (subindex = 1; subindex <= 4; subindex++)
    {
        if (read_probe_sdo(slave, 0x1018, (uint8)subindex, 4, &value) < 0)
            return;
    }

#if SOEM_ZERO_PDO_TEST
    if (select_combined_pdo(slave) < 0)
        return;
#endif

    for (i = 0; i < 2; i++)
    {
        if (read_probe_sdo(slave, pdo_assignments[i], 0, 1, &assignment_count) < 0)
            return;

#if SOEM_ZERO_PDO_TEST
        if (assignment_count != 1U)
        {
            printf("Zero-output PDO test requires one mapping in 0x%04X\r\n", (unsigned)pdo_assignments[i]);
            return;
        }
#endif

        for (subindex = 1; subindex <= assignment_count; subindex++)
        {
            if (read_probe_sdo(slave, pdo_assignments[i], (uint8)subindex, 2, &value) < 0)
                return;

#if SOEM_ZERO_PDO_TEST
            if (value != expected_maps[i])
            {
                printf("Zero-output PDO test requires mapping 0x%04X\r\n", (unsigned)expected_maps[i]);
                return;
            }
            if (read_probe_pdo_mapping(slave, (uint16)value, expected_entries[i],
                                       sizeof(expected_entries[i]) / sizeof(expected_entries[i][0])) < 0)
                return;
#else
            if (read_probe_pdo_mapping(slave, (uint16)value, NULL, 0) < 0)
                return;
#endif
        }
    }

#if SOEM_ZERO_PDO_TEST
    run_zero_pdo_test(slave);
#else
    printf("Read-only probe complete. Slave remains in PREOP.\r\n");
#endif
}
#endif

int main(void)
{
	uint8_t flag=0;
	int64 toff, gl_delta;
	
	dorun = 0;
	/* 初始化LED */
	LED_GPIO_Config();
	
	/* 初始化按键 */
	Key_GPIO_Config();
	
	/* 初始化调试串口，一般为串口1 */
	Debug_USART_Config();
	
	/* 初始化系统滴答定时器 */	
	SysTick_Init();
	
#if !SOEM_PREOP_PROBE
	TIM3_Config(999,899);//10ms定时器
#endif

	/* Configure ethernet (GPIOs, clocks, MAC, DMA) */
  ETH_BSP_Config();	
  printf("LAN8720A BSP INIT AND COMFIGURE SUCCESS\n \r");
  ethernetif_init();
	osal_usleep(5000000);
#if SOEM_PREOP_PROBE
  probe_slave_preop("eth0");
#else
  simpletest("eth0");
#endif
	
	while(1);
	return 0;

}

/**
  * @brief  通用定时器3中断初始化
  * @param  period : 自动重装值。
  * @param  prescaler : 时钟预分频数            1000          900
  * @retval 无                             100000        9
  * @note   定时器溢出时间计算方法:Tout=((period+1)*(prescaler+1))/Ft us.
  *          Ft=定时器工作频率,为SystemCoreClock/2=90,单位:Mhz
  */
static void TIM3_Config(uint16_t period,uint16_t prescaler)
{
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3,ENABLE);  ///使能TIM3时钟
	
	TIM_TimeBaseInitStructure.TIM_Prescaler=84 - 1;//prescaler;//9 - 1;  //定时器分频
	TIM_TimeBaseInitStructure.TIM_CounterMode=TIM_CounterMode_Up; //向上计数模式
	TIM_TimeBaseInitStructure.TIM_Period=SYNC0TIME - 1 ;//period;//100000 - 1;   //自动重装载值
	TIM_TimeBaseInitStructure.TIM_ClockDivision=TIM_CKD_DIV1; 
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
	
	TIM_TimeBaseInit(TIM3,&TIM_TimeBaseInitStructure);
	
	//NVIC_InitTypeDef NVIC_InitStructure;
  NVIC_PriorityGroupConfig(NVIC_PriorityGroup_0);
	
	NVIC_InitStructure.NVIC_IRQChannel=TIM3_IRQn; //定时器3中断
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=0x0; //抢占优先级1
	NVIC_InitStructure.NVIC_IRQChannelSubPriority=0x03; //子优先级3
	NVIC_InitStructure.NVIC_IRQChannelCmd=ENABLE;
	
	NVIC_Init(&NVIC_InitStructure);
	
	TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
	TIM_ITConfig(TIM3,TIM_IT_Update,ENABLE); //允许定时器3更新中断
	TIM_Cmd(TIM3,ENABLE); //使能定时器3
	
	
}

/**
  * @brief  定时器3中断服务函数
  * @param  无
  * @retval 无
  */
void TIM3_IRQHandler(void)
{
	if(TIM_GetITStatus(TIM3,TIM_IT_Update)==SET) //溢出中断
	{
		app_time_base += SYNC0TIME*1000;
		pdoTimeFlag = 1;
		if (dorun==0){	
		  ec_send_processdata();//主站数据发送
		  ec_pdo_outframe();
		}
		else {
//			ecat_app();
		}
		//LED2=!LED2;
		LocalTime+=10;//10ms增量
	}
	TIM_ClearITPendingBit(TIM3,TIM_IT_Update);  //清除中断标志位
}
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/

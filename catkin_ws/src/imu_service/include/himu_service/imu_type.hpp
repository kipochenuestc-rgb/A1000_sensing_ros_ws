#pragma once

#include <linux/types.h>


#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))

#define SPI_DATA (130)
#define SPI_READ_DATA (160)
#define SPI_MODE_0  (0|0)           // mode 0
#define SPI_MODE_1  (0|SPI_CPHA)    // mode 1
#define SPI_MODE_2  (SPI_CPOL|0)    // mode 2
#define SPI_MODE_3  (SPI_CPOL|SPI_CPHA) // mode 3

#define M_PI   3.14159265358979323846
#define ABNORMAL_TIME_INTERVAL_US (50 * 1000 * 1000)

extern uint32_t nbytes;

#define BUF_SIZE  (512u)
#define HYIMU_SIZE  (256u)
#define VALID     (1u)
#define INVALID   (0u)

void __imudebug(uint32_t type, const char *format, ...);
#define PRT(type,fmt, ...)	__imudebug((uint32_t)type,fmt, ##__VA_ARGS__)

enum
{
	DUMP_LOG_TYPE_NONE = 0,
	DUMP_LOG_TYPE_TIME = 1,
	DUMP_LOG_TYPE_READBUF = 2,
	DUMP_LOG_TYPE_PARABUF = 4,
	DUMP_LOG_TYPE_RCMCNT = 8,
	DUMP_LOG_TYPE_INJECT = 16,
	DUMP_LOG_TYPE_ALL = 31
};

//#define NO_DATA_LOG "./IMU_no_data_log.txt"


typedef struct
{
	uint16_t 	Year;
	uint8_t 	Month; 
	uint8_t 	Day; 
	uint8_t 	Hour; 
	uint8_t 	Minute; 
	uint8_t 	Second;
	uint16_t 	Millisecond;
}GNSSUTCTIME;

typedef struct __attribute__((packed)){
	char     fst_header;
	char     sec_header;
	uint16_t data_size;

	uint8_t imu_update;           // imu update flag
	uint8_t pps_update;           // pps update flag
	uint8_t gnss_update;          // gnss update flag
	uint8_t err_update;           // error code update flag

	GNSSUTCTIME utctime;

	int32_t gyro[3];               // gyro_x,gyro_y,gyro_z
	int32_t accel[3];              // accel_x,accel_y,accel_z

	int64_t  gps_lat;              // 纬度
	int64_t  gps_lon;              // 经度
	int32_t  gps_alt_msl;          // 海拔高度
	uint16_t pos_east_err;         // 东向位置误差
	uint16_t pos_north_err;        // 北向位置误差
	uint16_t pos_alt_err;          // 高度位置误差
	uint16_t pos_accuracy;         // 位置误差

	int32_t  gps_vel_east;         // 东向速度
	int32_t  gps_vel_north;        // 北向速度
	int32_t  gps_vel_up;           // 天向速度
	uint16_t gps_vel_east_err;     // 东向速度误差
	uint16_t gps_vel_north_err;    // 北向速度误差
	uint16_t gps_vel_up_err;       // 天向速度误差
	uint16_t gps_vel_accuracy;     // 三维速度误差
	uint32_t ground_speed;         // 地速
	uint16_t speed_accuracy;       // 速度误差

	char     pos_stauts;           // 定位状态
	uint8_t  diff_age;             // 差分信息断开时间

	uint16_t gps_bearing;          // 单天线航向角

	uint16_t hdop;                 // HDOP
	uint16_t pdop;                 // PDOP
	uint16_t edop;                 // EDOP
	uint16_t ndop;                 // NDOP
	uint16_t vdop;                 // VDOP

	uint8_t sig_in_view;           // 可见卫星数
	uint8_t hp_sig_in_view;        // C/N0 >= 38 dB-Hz的可见卫星数
	uint8_t use_sig_num;           // 参与解算卫星数
	uint8_t mean_cn;               // CN0平均值

	uint8_t ver;                   // Protocol Version
	uint8_t sta_arp_cnt;           // RTCM Msg 1005 / 1006 Count
	uint8_t ant_rcv_des_cnt;       // RTCM Msg 1033 Count
	uint8_t gps_msm_cnt;           // RTCM GPS MSM Count
	uint8_t qzss_msm_cnt;          // RTCM QZSS MSM Count
	uint8_t bds_msm_cnt;           // RTCM BDS MSM Count
	uint8_t gal_msm_cnt;           // RTCM GAL MSM Count
	uint8_t glo_msm_cnt;           // RTCM GLO MSM Count
	char    rsv_field;             // Reserve  Field

	uint8_t  gnss_status;
	uint8_t  imu_status;
	uint8_t  mcu_status;
	uint8_t  rtcm_status;

	uint8_t  reserve;
	uint8_t data_crc[3];           // From head to Reserve
	char    tail;
}IPSDATA;

enum
{
	SPI_DATA_AA55_FRAME = 1,
	SPI_DATA_BB55_FRAME,
	SPI_DATA_CC55_FRAME
};

typedef struct {
    uint8_t data[SPI_DATA+2]; 
    int length; 
	uint64_t time;            
} SPIData;

enum
{
	QX_FRAME_TYPE_GGATT,
	QX_FRAME_TYPE_IMU,
	QX_FRAME_TYPE_RMC,
	QX_FRAME_TYPE_GNGGA,
	QX_FRAME_TYPE_VERSION,
	QX_FRAME_TYPE_MAX
};

// struct __attribute__((aligned(1))) SendQXdataStr
struct __attribute__((packed)) SendQXdataStr
{
	char start[2];
	char cmd;
	uint8_t datasize;
	uint32_t VehSpdAvg;
	uint8_t TrShftLvrPos;
	uint32_t reserve;
	uint8_t CRC;
	char Tail[2];
};

struct QXGGATT
{
    char messageID[12];
    // double UTCtime;
	char UTCtime[12];
    double Lat;
    char uLat;
    double Lon;
    char uLon;
    uint32_t FS;
    uint32_t numSv;
    double HDOP;
    double Msl;
    char uMsl;
    double Sep;
    char uSep;
    double DiffAge;
    double DiffSta;
    uint32_t Flag;
    double Roll;
    double Pitch;
    double Yaw;
    long double  AccX;
    long double  AccY;
    long double  AccZ;
    long double  AngX;
    long double  AngY;
    long double  AngZ;
	long double  VE;
	long double  VN;
	long double  VU;
	float VERmc;
	float VNRmc;
	float VURmc;
	float LERmc;
	float LNRmc;
	float LURmc;
	char Date[8];
    uint16_t CS;
};

struct HYIMU
{
    char messageID[8];
    double IMUtime;
    double  AccX;
    double  AccY;
    double  AccZ;
    double  AngX;
    double  AngY;
    double  AngZ;
	double  Wspeed;
    uint16_t CS;
};

typedef struct {
	int frm_type = -1;
	int length = 0; 
	uint64_t time = 0;
    char data[BUF_SIZE] = {0};
} SCIData;

typedef struct {
    char data[HYIMU_SIZE];
    int length; 
	uint64_t time;
} HYIMUdata;
//产品型号：	   	   	   	   	67111抛光机
//产品名称：            	   	合力特恒速控制板程序
//单片机型号:       	   	   	MC32F7341A0H,SOP-8
//时钟频率:        	   	   	16MHz(Internal RC)
//系统时钟：	       	   	   	1MHZ(16M/16)
//编写:  	       	   	   	HEBing
//日期:  	       	       	2021/05/24
//看门狗:             	   	   	开启
//复位:              	   	   	内部
//版本:          	   	   	   	A0
//修改记录:
 //V0 2020-05-24初稿
//120V 60HZ 10700-32000RPM直接输出 1-6 恒速
//输出600-3500RPM（5200-30333）
#include   	   	   	   	"mc32f7342.h"          	       	   	   	//寄存器定义头文件
#define    	   	   	   	EnableTotalINT         	       	   	   	GIE=1          	       	       	//打开总中断---与一般的MCU控制方法都不同
#define    	   	   	   	DisableTotalINT        	       	   	   	GIE=0          	       	       	//关闭总中断
//=================AD转换通道定义===========================================
//#define          	   	VRGradeAD_channel          	       	   	0x00//工作电流AD口,MOS内阻取样，AN0
//#define          	   	IOAD_channel           	       	   	0x10//电池包B1节点电压,上阻10K,无下阻,1/1 AIN1
#define            	   	VRAD_channel                   	   	   	0x20//未使用AIN2
#define            	   	VRGradeAD_channel                  	0x30//工作电压AD口，铜铂取样，AIN3
//#define          	   	B4_VIN_AD_channel                  	   	0x40//电池包B4节点电压,上阻300K,下阻100K,1/4 AIN4
//#define              	B2_VIN_AD_channel                      	0x50//电池包B2节点电压,上阻100K,下阻100K,1/2 AIN5
//#define              	B3_VIN_AD_channel          	       	   	0x60//电池包B3节点电压,上阻200K,下阻100K,1/3 AIN6
//#define          	   	BT_VIN_AD_channel      	       	   	   	0x70//电池包BT节点电压,上阻120K,下阻30K,1/5 AIN7
//#define              	NTC_BT_AD_channel              	       	0x80//电池温度NTC通道上阻10K，下阻NTC 10K B3435 AIN8
//#define              	ID_AD_channel              	       	   	0x90//ID通道过流保护档位AIN9
//#define          	   	IO_channel         	       	   	   	   	0xA0//充电电流值AIN10
//#define              	NTC_MOS_AD_channel             	   	   	0xB0//MOS温度NTC通道上阻10K，下阻NTC 10K B3435 AIN11
//#define              	Charg_IN_AD_channel            	   	   	0xC0//充电器输入识别通道,上阻10K，下阻2K，AIN12
//#define              	VRAD_channel               	   	   	   	0xD0//调速电压输入AIN13
#define        	       	GND_channel                    	   	   	0xE0//片内GND
#define	   	   	   	   	VDD_C4_channel                 	   	   	0xF0//内部VDD/4

#define    	       	   	VREF_2V        	       	       	   	   	0x00//参考电压2V
#define    	       	   	VREF_VDD       	       	       	   	   	0x0C//参考电压VDD
//=================AD转换通道定义==========================================
#define    	   	   	   	KP 	   	   	   	   	   	   	   	   	   	12//KP为5
#define    	   	   	   	KI 	   	   	   	   	   	   	   	   	   	1//KI为/5,相当于0.2
#define    	   	   	   	KD 	   	   	   	   	   	   	   	   	   	6//KD为/8,相当于0.125
////=================IO口定义==========================================
#define    	       	   	ZeroIn             	       	       	   	P00D//过零点输入口
#define    	       	   	SensorIn               	       	       	P17D//速度感应输入口
#define    	       	   	TRIAC_SW_ON            	       	       	P13OE=1;P14OE=1;P13D=0;P14D=0//可控硅控制脚
#define    	       	   	TRIAC_SW_OFF           	       	       	P13OE=0;P14OE=0//可控硅控制脚
//#define      	       	   	PDT                	       	       	   	P22D//速度感应输入口
//=================IO口定义==========================================
//=================位变量定义==========================================
//位定义
typedef union{
unsigned char byte;
struct{
           	unsigned char bit0:1;
           	unsigned char bit1:1;
           	unsigned char bit2:1;
           	unsigned char bit3:1;
           	unsigned char bit4:1;
           	unsigned char bit5:1;
           	unsigned char bit6:1;
           	unsigned char bit7:1;
}bits;
}flag;

flag Flag1;
//Flag1.byte=0;
//BITS_T Flag1;
#define                        	   Soft_starting_ON_Flag               	   	Flag1.bits.bit0
#define                    	       VRAD_ON_Flag                    	       	Flag1.bits.bit1
#define                        	   IOAD_ON_Flag                    	   	   	Flag1.bits.bit2
#define                        	   Work_ON_Flag                    	   	   	Flag1.bits.bit3
#define                        	   RePowerOn_Flag                  	   	Flag1.bits.bit4
#define                        	   TurnSpeedOn_Flag                    	   	Flag1.bits.bit5


//=================位变量定义==========================================
#define    	   	   	NOP10  	Nop();Nop();Nop();Nop();Nop();Nop();Nop();Nop();Nop();Nop()
//=================函数申明区====================
void   	       	   	   	initial(void);   //初如化
uint       	       	   	SampleRelatedChannel(uchar channel,uchar VREF); //AD转换
uint       	       	   	SampleRelatedChannel_IO_AD(uchar channel,uchar VREF); //AD转换
void               	   	InitRam(void);//清寄存器
void                   	Delay1mS_1M(uint i);//延时子程序
void   	   	   	   	   	AD_Init_mode(void);//AD修调程序
void   	       	   	   	VR_AD_Convert_Grade(void);//将调速电位器电压AD值转换为对应速度档位
void   	       	   	   	VRGrade_Convert(void);//换算速度档位值
void   	       	   	   	VRGradePluesNum_Convert(void);//换算速度档位值
//====================定义数组=========================== 
//const uint   	   	VR_DelayTime[15] ={5800,5700,5600,5425,5250,5050,4850,4625,4400,4025,3650,3225,2800,2400,2000};
//const uint   	   	SpeedFineControl[21]={143,166,190,190,190,206,222,237,237,237,253,269,285,285,285,300,316,332,332,332,420};
const uint 	   	   	SpeedPulseNum[15]={69,93,116,139,162,185,208,231,254,277,300,324,347,375,404};
//const uint   	   	   	SpeedPulseNum[15]={69,93,116,139,162,185,208,231,254,277,300,324,347,375,404};
//====================定义数组===========================
//=================变量申明区==================== 
uchar  	        ABuf,StatusBuf;//中断现场保护变量
uint   	   	   	AD_Init;//修调寄存器
uchar  	   	   	Data_OSADJCR;
uchar  	   	   	ADH_temp,ADL_temp;
//======================================
uint   	   	   	VR_AD,Last_VR_AD,VRGradeAD;
uchar  	    Current_grade,Last_grade,Current_MainGrade,Last_MainGrade; 
uint   	   	   	TRIACDelayTime,TRIACDelayTimeBasic,TRIACDelayTimeTemp;
uint   	   	   	TRIACDelayTemp;
uint   	   	   	MaxSpeedPulseNum;

uint   	   	    SpeedFineControlValue;
uint   	   	   	SpeedFineControlJi;

uchar  	   	   	Time_Ji;
uchar  	   	   	T050mSJi;
uchar  	   	   	WaitIOADTimeJi;
uchar  	   	   	OverIOTimeJI;
//uchar	   	   	DelayTimeFeedback;
//uint 	   	   	SpeedMeasureValueTemp;

signed int 	Error,Error1,Error2,Error3,Error4,Error5;
signed int 	   	KPErrorSum,KIErrorSum,KDErrorSum,ErrorCalOut;
uint   	   	   	ErrorTemp;
//uchar	SoftrootValue;

uint   	   	   	IO_ValueTemp;
uchar  	   	   	RxdData,RxdDataNum,RxdDataCal,RxdLoopJi;
//===========================主程序开始========================================
void            main(void)
{
   	   	   	//TRIAC_SW_OFF;//关闭可控硅
   	   	   	initial();//初始化单片机  
   	   	   	InitRam();//清零所有RAM  
   	   	   	//RePowerOn_Flag=0;
   	   	   	TRIACDelayTime=4800;//1700开始软启动    	   	   	
   	   	   	T0IF=0;//清T0中断
   	   	   	T0IE=1;//打开T0中断
   	   	   	T0EN=1;//T0计数开始	   	   	
   	   	   	KBCR=0x80;//只开P17KE	   	   	   	   	   	   	   	   	   	   	   	   	
   	   	   	KBIF=0;//清过零中断标志位
   	   	   	KBIE=1;//开过零中断 	   	   	
   	   	   	INT0IF=0;//清除霍尔外部中断标志位
   	   	   	INT0IE=1;//打开霍尔外部中断	   	   	   	   	   	
   	   	   	EnableTotalINT;	
//====================AD修调=======================
/*     	   	   	AD_Init_mode();// AD修调程序，解决零点飘移！
   	   	   	OSADJEN=0;//关闭 ADC 零点偏移修调模式
   	       	ADCR1=0x13;//高8位,低4位参考AD时钟FHIRC/16=16M/16=1M,采样15ADCLK
   	   	   	Delay1mS_1M(10);//延时时50MS  	   	   	
   	   	   	AD_Init=SampleRelatedChannel(GND_channel,VREF_2V); 
   	   	   	if(AD_Init>0)
   	   	   	  {
   	   	   	   	AD_Init_mode();// AD修调程序，解决零点飘移！
   	   	   	   	OSADJEN=0;//关闭 ADC 零点偏移修调模式
   	   	   	   	//ADCR1=0x13;//高8位,低4位参考AD时钟FHIRC/16=16M/16=1M,采样15ADCLK   	   	   	   	  
   	   	   	  }
   	   	   	ADCR1=0x13;//高8位,低4位参考AD时钟FHIRC/16=16M/16=1M,采样15ADCLK 	 */    	   	  
//====================AD修调===================================  	   	   	
//====================标志位及变量初始化======================  	   	
   	   	   	Flag1.byte=0;//清标志寄存器
   	   	    Delay1mS_1M(100);//延时时50MS
   	   	   	
//====================标志位及变量初始化====================== 
//====================检测是否进入老化模式====================== 	   	 
   	   	   	//ST=Idle_ST;//默认进入待机程序
//=================程序跳转循环========================
   	   	   	//while(1){ClrWdt();} 
			VRGradeAD=SampleRelatedChannel(VRGradeAD_channel,VREF_VDD); //AD转换1.2ms
			
   	   	   	VRGradeAD=SampleRelatedChannel(VRGradeAD_channel,VREF_VDD); //AD转换1.2ms
   	   	   	VRGrade_Convert();
   	   	   	Last_MainGrade=Current_MainGrade;
   	   	   	MaxSpeedPulseNum=SpeedPulseNum[Current_MainGrade];
   	   	   	//TRIACDelayTime=VR_DelayTime[Current_MainGrade];
			
   	   	   	VR_AD=SampleRelatedChannel(VRAD_channel,VREF_VDD); //AD转换1.2ms
			VR_AD=SampleRelatedChannel(VRAD_channel,VREF_VDD); //AD转换1.2ms
				
   	   	   	Last_VR_AD=VR_AD+50;
   	   	   	VR_AD_Convert_Grade();//将调速电位器电压AD值转换为对应速度档位
   	   	   	Last_grade=Current_grade;  	
   	   	   	VRGradePluesNum_Convert();

   	   	   	 //TRIACDelayTimeBasic=VR_DelayTime[Current_MainGrade];
   	   	   	 TRIACDelayTimeBasic=4800;//上电转速，手柄按压时的调速值 ，程序动行一次
   	   	   	 if(Current_grade==20)
   	   	   	  {
   	   	   	    TRIACDelayTime=TRIACDelayTimeBasic; 
   	   	   	  }
   	   	   	 else
   	   	   	  {
   	   	   	   	TRIACDelayTemp=(5800-TRIACDelayTimeBasic)/20;
   	   	   	   	TRIACDelayTemp*=Current_grade;
   	   	   	   	TRIACDelayTime=5800-TRIACDelayTemp;
   	   	   	  }	



   //  	   	   	TRIACDelayTime=6000;//1700开始软启动
   //  	   	   	SpeedFineControlValue=40;
//============================主程序开始==================================  	   	   	
   	   	   	while(1)
   	   	   	 {
   	   	   	   	ClrWdt();
   	   	   	   	if(VRAD_ON_Flag)
   	   	   	   	  { 
   	   	   	   	   	VRAD_ON_Flag=0;
   	   	   	   	   	VR_AD=SampleRelatedChannel(VRAD_channel,VREF_VDD); //AD转换1.2ms
   	   	   	   	   	VRGradeAD=SampleRelatedChannel(VRGradeAD_channel,VREF_VDD); //AD转换1.2ms
   	   	   	   	   	VRGrade_Convert();
   	   	   	   	   	if(Last_MainGrade!=Current_MainGrade)
   	   	   	   	   	  {
   	   	   	   	   	   	Last_MainGrade=Current_MainGrade;
   	   	   	   	   	   	MaxSpeedPulseNum=SpeedPulseNum[Current_MainGrade];
   	   	   	   	   	   	VR_AD_Convert_Grade();//将调速电位器电压AD值转换为对应速度档位
   	   	   	   	   	   	VRGradePluesNum_Convert();
   	   	   	   	   	  }
   	   	   	   	   	VR_AD+=50;//增大50，最低为50进行比较，避免出现进行减法计算时为负数
   	   	   	   	   	if((VR_AD>(Last_VR_AD+50))||(VR_AD<(Last_VR_AD-50)))
   	   	   	   	   	   	{
   	   	   	   	   	   	 Last_VR_AD=VR_AD;
   	   	   	   	   	   	 VR_AD-=50;//
   	   	   	   	   	   	 VR_AD_Convert_Grade();//将调速电位器电压AD值转换为对应速度档位  	       	       	       	       	       	       	       	       	       	
   	   	   	   	   	   	 if(Last_grade!=Current_grade)
   	   	   	   	   	   	  {  
   	   	   	   	   	   	   	Last_grade=Current_grade; 
   	   	   	   	   	   	   	VRGradePluesNum_Convert();
/*    	   	   	   	   	   	   	if(RePowerOn_Flag)
   	   	   	   	   	   	   	{
   	   	   	   	   	   	   	 //TRIACDelayTimeBasic=VR_DelayTime[Current_MainGrade];
   	   	   	   	   	   	   	 TRIACDelayTimeBasic=4800;//上电运行后的最低设定转速
   	   	   	   	   	   	   	 if(Current_grade==20)
   	   	   	   	   	   	   	  {
   	   	   	   	   	   	   	   	TRIACDelayTime=TRIACDelayTimeBasic; 
   	   	   	   	   	   	   	  }
   	   	   	   	   	   	   	 else
   	   	   	   	   	   	   	  {
   	   	   	   	   	   	   	   	TRIACDelayTemp=(5800-TRIACDelayTimeBasic)/20;
   	   	   	   	   	   	   	   	TRIACDelayTemp*=Current_grade;
   	   	   	   	   	   	   	   	TRIACDelayTime=5800-TRIACDelayTemp;
   	   	   	   	   	   	   	  }	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	 
   	   	   	   	   	   	   	} */
   	   	   	   	   	   	  }//换档结束          	       	       	       	       	       	       	       	       	       	       	       	
   	   	   	   	   	   	}//调整值AD比较结束   	
//===================PID调整==========================================   	   	   	   	   	  
   	   	   	   	   	  if(TurnSpeedOn_Flag)
   	   	   	   	   	   {
   	   	   	   	   	   	 TurnSpeedOn_Flag=0;
   	   	   	   	   	   	KIErrorSum=KI*Error;//KI
   	   	   	   	   	   	KDErrorSum=(Error+Error1+Error2+Error3+Error4+Error5)/KD;//KI
   	   	   	   	   	   	//KIErrorSum=(Error+Error1+Error2+Error3+Error4+Error5)/KI;//KI
   	   	   	   	   	   	KPErrorSum=(Error-Error1)*KP;//KP
   	   	   	   	   	   	ErrorCalOut=KPErrorSum+KIErrorSum+KDErrorSum;
   	   	   	   	   	   	//ErrorCalOut=KPErrorSum+KIErrorSum;
   	   	   	   	   	   	//ErrorCalOut=KPErrorSum+KDErrorSum;
   	   	   	   	   	   	//ErrorCalOut=KPErrorSum;
   	   	   	   	   	   	Error5=Error4;
   	   	   	   	   	   	Error4=Error3;
   	   	   	   	   	   	Error3=Error2;
   	   	   	   	   	   	Error2=Error1;
   	   	   	   	   	   	Error1=Error;  	   	 
   	   	   	   	   	   	ErrorTemp=(uint)ErrorCalOut; 
   	   	   	   	   	   	 //====================粗反馈加减速=============
   	   	   	   	   	   	 //if(Soft_starting_ON_Flag==0)
   	   	   	   	   	   	   //{
   	   	   	   	   	   	   	if(ErrorTemp>=0x8000)//为负值，表示要减速   
   	   	   	   	   	   	   	  {
   	   	   	   	   	   	   	   	ErrorTemp^=0xFFFF;//异或取反
   	   	   	   	   	   	   	   	ErrorTemp++;//加1，转换为原理绝对值
   	   	   	   	   	   	   	   	if(ErrorTemp>=500){ErrorTemp=500;}
   	   	   	   	   	   	   	   	if(ErrorTemp>=1)//转速的误差范围
   	   	   	   	   	   	   	   	 {
   	   	   	   	   	   	   	   	   	TRIACDelayTime+=ErrorTemp; 	   	   	   	   	  
   	   	   	   	   	   	   	   	   	if(TRIACDelayTime>6250)//上电后反馈后能回到的最低转速
   	   	   	   	   	   	   	   	   	  {
   	   	   	   	   	   	   	   	   	  TRIACDelayTime=6250;
   	   	   	   	   	   	   	   	   	  }	   	   	   	   	   	   	 
   	   	   	   	   	   	   	   	 } 	   	   	   	   	   	   	   	   	   	  
   	   	   	   	   	   	   	  }
   	   	   	   	   	   	   	 else //为正值，表示要加速
   	   	   	   	   	   	   	  {
   	   	   	   	   	   	   	   	if(ErrorTemp>=500){ErrorTemp=500;} 
   	   	   	   	   	   	   	   	if(ErrorTemp>=1)//转速的误差范围
   	   	   	   	   	   	   	   	 {
   	   	   	   	   	   	   	   	   	if(TRIACDelayTime>=ErrorTemp)//加速
   	   	   	   	   	   	   	   	   	 { 	   	   	   	   	   	 
   	   	   	   	   	   	   	   	   	   	TRIACDelayTime-=ErrorTemp; 	   	   	   	   	   	
   	   	   	   	   	   	   	   	   	 }
   	   	   	   	   	   	   	   	   	else 
   	   	   	   	   	   	   	   	   	 {
   	   	   	   	   	   	   	   	   	   	TRIACDelayTime=500; 
   	   	   	   	   	   	   	   	   	 }

   	   	   	   	   	   	   	   	   	if(TRIACDelayTime<500)
   	   	   	   	   	   	   	   	   	  {      
   	   	   	   	   	   	   	   	   	   	TRIACDelayTime=500;
   	   	   	   	   	   	   	   	   	  }    	   	   	   	   	   	 
   	   	   	   	   	   	   	   	}  	   	   	   	   	
   	   	   	   	   	   	   	  }
   	   	   	   	   	   	   	//} 
   	   	   	   	   	   	 //====================粗反馈加减速============= 	   	   	   	   	   	 
   	   	   	   	   	   }   	   	   	   	   	   	  
//===================PID调整==========================================   	   	   	   	   	  


   	   	   	   	   	   	
//===================发送数据==========================================
/* 	   	   	   	   	IO_ValueTemp=TRIACDelayTime;
   	   	   	   	   	RxdData=(uchar)(IO_ValueTemp&0x00FF);
   	   	   	   	   	RxdDataNum=0x01;   	   	   	   	   	
   	   	   	   	   	P25D=0;//起始位
   	   	   	   	   	NOP10;
   	   	   	   	   	for(RxdLoopJi=8;RxdLoopJi>0;RxdLoopJi--)
   	   	   	   	   	{
   	   	   	   	   	   	RxdDataCal=RxdData&RxdDataNum;
   	   	   	   	   	   	if(RxdDataCal){P25D=1;}
   	   	   	   	   	   	else{P25D=0;}
   	   	   	   	   	   	NOP10;
   	   	   	   	   	   	RxdDataNum<<=1;
   	   	   	   	   	}
   	   	   	   	   	P25D=1;//停止位
   	   	   	   	   	NOP10; 	   	   	   	   	
   	   	   	   	   	
   	   	   	   	   	RxdData=(uchar)((IO_ValueTemp>>8)&0x00FF);
   	   	   	   	   	RxdDataNum=0x01;   	   	   	   	   	
   	   	   	   	   	P25D=0;//起始位
   	   	   	   	   	NOP10;
   	   	   	   	   	for(RxdLoopJi=8;RxdLoopJi>0;RxdLoopJi--)
   	   	   	   	   	{
   	   	   	   	   	   	RxdDataCal=RxdData&RxdDataNum;
   	   	   	   	   	   	if(RxdDataCal){P25D=1;}
   	   	   	   	   	   	else{P25D=0;}
   	   	   	   	   	   	NOP10;
   	   	   	   	   	   	RxdDataNum<<=1;
   	   	   	   	   	}
   	   	   	   	   	P25D=1;//停止位
   	   	   	   	   	NOP10; 	   	 */	   	   	   	  
   	   	   	   	  
   	   	   	   	  }	
   	   	   	 } 	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   	   
//=================程序跳转循环========================
}//主程序结束
//================/换算速度档位值====================
void   	       	   	   	VRGradePluesNum_Convert(void)
{
//换算速度档位值
   	   	   	uint   	CalTemp,CalTemp2;
   	   	   	//CalTemp2=SpeedPulseNum[0];
   	   	   	if(Current_grade==0){SpeedFineControlValue=60;} //400RPM
   	   	   	else if(Current_grade==20){SpeedFineControlValue=MaxSpeedPulseNum;} //最高限速转速
   	   	   	else
   	   	   	 {
   	   	   	   	CalTemp=MaxSpeedPulseNum-60;
   	   	   	   	CalTemp*=Current_grade;
   	   	   	   	CalTemp/=20;
   	   	   	   	SpeedFineControlValue=CalTemp+60;
   	   	   	 }
   //  	SpeedFineControlValue=MaxSpeedPulseNum;
}
//================/换算速度档位值====================
//================换算速度档位值====================
void   	       	   	   	VRGrade_Convert(void)
{
//换算速度档位值  	
   	   	   	if(VRGradeAD>=3976){Current_MainGrade=14;}
   	   	   	else if(VRGradeAD>=3700){Current_MainGrade=13;}
   	   	   	else if(VRGradeAD>=3350){Current_MainGrade=12;}
   	   	   	else if(VRGradeAD>=3000){Current_MainGrade=11;}
   	   	   	else if(VRGradeAD>=2720){Current_MainGrade=10;}
   	   	   	else if(VRGradeAD>=2400){Current_MainGrade=9;}
   	   	   	else if(VRGradeAD>=1946){Current_MainGrade=8;} 	   	   	
   	   	   	else if(VRGradeAD>=1639){Current_MainGrade=7;}
   	   	   	else if(VRGradeAD>=1331){Current_MainGrade=6;}
   	   	   	else if(VRGradeAD>=1034){Current_MainGrade=5;}
   	   	   	else if(VRGradeAD>=737){Current_MainGrade=4;}
   	   	   	else if(VRGradeAD>=481){Current_MainGrade=3;}
   	   	   	else if(VRGradeAD>=235){Current_MainGrade=2;}
   	   	   	else if(VRGradeAD>=113){Current_MainGrade=1;}  	   	   	
   	   	   	else{Current_MainGrade=0;}
}
//================换算速度档位值====================
//================将调速电位器电压AD值转换为对应速度档位====================
void   	       	VR_AD_Convert_Grade(void)
{
//将调速电位器电压AD值转换为对应速度档位 	
   	uint   	VR_ADTemp;
   	if(VR_AD>=4096)
   	   {VR_ADTemp=0;}
    else
   	   {
   	   	VR_ADTemp=4096-VR_AD;   
   	   }
   	   	//VR_ADTemp=VR_AD;
   	   	if(VR_ADTemp<196)
   	   	 {
   	   	  Current_grade=0; 
   	   	 }
   	   	else if(VR_ADTemp>=3920)
   	   	 {
   	   	  Current_grade=20;  
   	   	 }
   	   	else 
   	   	 {
   	   	  Current_grade=VR_ADTemp/196;  
   	   	 } 
		 if(Current_grade>=16){Current_grade=20;}
		 
}
//================将调速电位器电压AD值转换为对应速度档位====================
//=========================AD修调程序=======================
void   	   	   	   	  AD_Init_mode(void)
{
//AD修调程序   	
//修调过程：
//1、修调值调设为0，AD转换值为0就调为正偏最大，然后再慢慢差小，直到AD值为0或修调值为0为止。
//2、修调值调设为0，AD转换值大于0，为调负偏，慢慢加大修调值，直到个修调值最大或AD值为0为止。
   	   	ADCR0=0xe0;//2V参考电压 通道GND
   	   	OSADJEN=1;//使能 ADC 零点偏移修调模式
   	   	ADCR1=0x33;//FHIRC/64,15个ADCLK
   	   	OSADJCR&=0xc0;//修调值从零开始，负向修调0，低6位全为0   	 
   	   	ADEN=1;
   	   	ADEOC=0;
   	   	while(ADEOC==0);//等待转换结束               	   	   	
   	   	ADH_temp=ADRH;
   	   	ADL_temp=ADRL; 	   	   	   	 
   	   	if((ADH_temp==0)&&(ADL_temp==0))//如果转换结果为0
   	   	   	{
   	   	   	   	OSADJCR|=0x3f;//正向修调最大值
   	   	   	   	Data_OSADJCR=OSADJCR&0x1f;//保存正向修调最大值变量
   	   	   	   	while(1)
   	   	   	   	   	{ 
   	   	   	   	   	   	if(Data_OSADJCR==0x00) {return;}
   	   	   	   	   	   	else
   	   	   	   	   	   	{
   	   	   	   	   	   	   	ADEOC=0;
   	   	   	   	   	   	   	while(ADEOC==0);
   	   	   	   	   	   	   	   	{
   	   	   	   	   	   	   	   	   	ADH_temp=ADRH;
   	   	   	   	   	   	   	   	   	ADL_temp=ADRL;
   	   	   	   	   	   	   	   	   	if((ADH_temp==0)&&(ADL_temp==0)){return;}
   	   	   	   	   	   	   	   	}
   	   	   	   	   	   	}
   	   	   	   	   	   	OSADJCR--;
   	   	   	   	   	   	Data_OSADJCR=OSADJCR&0x1f;
   	   	   	   	   	}
   	   	   	}
   	   	else
   	   	{
   	   	   	Data_OSADJCR=OSADJCR&0x1f;
   	   	   	while(1)
   	   	   	   	{
   	   	   	   	   	if(Data_OSADJCR==0x1f) {return;}
   	   	   	   	   	else
   	   	   	   	   	   	{
   	   	   	   	   	   	   	ADEOC=0;
   	   	   	   	   	   	   	while(ADEOC==0);
   	   	   	   	   	   	   	{
   	   	   	   	   	   	   	   	ADH_temp=ADRH;
   	   	   	   	   	   	   	   	ADL_temp=ADRL;
   	   	   	   	   	   	   	   	if((ADH_temp==0)&&(ADL_temp==0)) {return;}
   	   	   	   	   	   	   	}
   	   	   	   	   	   	}
   	   	   	   	   	OSADJCR++;
   	   	   	   	   	Data_OSADJCR=OSADJCR&0x1f;
   	   	   	   	}
   	   	}  	   	       	   	
}
//=========================AD修调程序=======================
//================清寄存器====================
void    InitRam(void)
{
//清寄存器 	
        __asm 
//=================先清0x100-0x17F=============
        movai      	0x01
        movra      	FSR1
        movai      	0x7F
        movra      	FSR0
        clrr       	INDF2
        djzr   	   	FSR0  
        goto       	$-2
        clrr        INDF2 
//=================先清0x100-0x17F=============
//=================再清0x00-0xFF=============
        movai      	  0xFF
        movra      	  FSR0
        clrr       	  INDF0
        djzr   	    FSR0  
        goto       	  $-2
        clrr        INDF0  
//=================再清0x00-0xFF=============   
        __endasm;
}
//================清寄存器====================
////======================初始化程序=====================
void initial(void)
{
//======================System clock======================== 
        //OSCM|=0x00;//工作模式寄存器CLKS: 0:高频时钟,1:低频时钟,低频LFEN: 0:停止(见备注) 1:持续工作 高频HFEN: 0:停止(见备注) 1:持续工作
                   //高频时钟做系统时钟，高频和低频STOP下停止工作
           	CLKS=0;//高速时钟作为系统时钟
           	LFEN=1;//低频时钟休眠持续工作.
           	HFEN=1;//高频时钟休眠持续工作。
//======================System clock========================         
//======================IO direction,上下拉======================== 
        IOP0=0x00;//上电开绿光和关闭电压检测开关P05为高
        IOP1=0x00;//pwm输出高电平输出电压7.8V
        IOP2=0x00;//所有IO为低
        OEP0=0x00;//P0口方向寄存器，0:INPUT,1:OUPUT;P05做输出,其余包括不使用的IO做输入
        OEP1=0x00;//P1口方向寄存器，0:INPUT,1:OUPUT;全部做做输入
        OEP2=0x30;//P2口方向寄存器，0:INPUT,1:OUPUT;P22做输出,其余包括不使用的IO做输入
   	   	TRIAC_SW_OFF;//关闭可控硅
        PUP0=0x00;//P0上拉寄存器，0:disenable,1:enable,All off
        PUP1=0x00;//P1上拉寄存器，0:disenable,1:enable,All off
        PUP2=0x00;//P2上拉寄存器，0:disenable,1:enable,All off
        PDP0=0x00;//P0下拉寄存器，0:disenable,1:enable
        PDP1=0x00;//P1下拉寄存器，0:disenable,1:enable
        PDP2=0x00;//P2下拉寄存器，0:disenable,1:enable
//======================IO direction,上下拉========================  
//======================Interrupt======================== 
        MCR=0x0F;//总中断全能位，看门狗标志位，低功耗休眠模式标志位，外部中断int0,int1触发信号设置00:上升，01:下降,1X:电平变化触发
        INTE=0x00;//-,ADIE,-,T2IE,INT1IE,INT0IE,T1IE,T0IE,全部中断关闭
        INTF=0x00;//-,ADIF,-,T2IF,INT1IF,INT0IF,T1IF,T0IF,清除全部中断标志
   	   	INTE1=0x00;
   	   	INTF1=0x00;
        KBCR=0x00;//关闭所有键盘中断
           	    //T1IE=1;//打开T1定时中断
//======================Interrupt======================== 
//======================AD======================== 
           	//ADCR0=;//ADCHS4,ADCHS3,ADCHS2,ADCHS1,ADCHS0,-,ADEOC,ADON
          ADCR1=0x13;//高8位,低4位参考AD时钟FHIRC/16=16M/16=1M,采样15ADCLK
          ADIOS0=0x0C;//P0口模拟数字口切换，0:数字,1:模拟AN0，AN2，AN5为模拟输入
          ADIOS1=0x00;//P1,P2口模拟数字口切换，0:数字,1:模拟,P03/AN13做模拟输入
   	   	  //OSADJCR=0x00;
   	   	  OSADJEN=0;//关闭0点漂移修补  
          ADEN=1;//使能AD模块
//======================AD======================== 
//======================PWM========================

//======================PWM======================== 
//======================Timer0,8位定时器,PWM======================== 
        T0CR=0x07;//25mS定时 FCPU 1M，1：128
        T0CNT=0xC2;//100K
        T0LOAD=0xC2;
        T0DATA=0x00;
//======================Timer0,8位定时器,PWM======================== 
//======================Timer1,16位定时器,PWM======================== 
        T1CR=0x00;//FCPU 1M，1：1 FHOSC 262MS计时
        T1CNTH=0xFF;//2K
        T1CNTL=0xFF;//2K
        T1LOADH=0xFF;
        T1LOADL=0xFF;
        T1DATAH=0x00;//输出12V
        T1DATAL=0x00;//T1用于做延时开可控硅计时
//======================Timer1,16位定时器,PWM======================== 
//======================Timer2,16位定时器======================== 
        T2CR=0x00;// FCPU 1M，1：1 FHOSC 262MS计时
        T2CNTH=0xFF;//
        T2CNTL=0xFF;//
        T2LOADH=0xFF;//
        T2LOADL=0xFF;//
//======================Timer2,16位定时器======================= 
//======================Timer3,8位定时器======================== 
        //T3CR=0x49;//
        //T3CNT=0xA0;//100K
        //T3LOAD=0xA0;
//======================Timer3,8位定时器======================= 
//======================IIC======================== 
        //IICCR=0x49;//
        //IICSR=0xA0;//100K
        //IICDR=0xA0;
   	   	  IICEN=0;//关闭IIC
//======================IIC======================= 
//======================IIC======================== 
        //IICCR=0x49;//
        //IICSR=0xA0;//100K
        //IICDR=0xA0;
//======================IIC======================= 
//======================EUART======================== 
        //SCON=0x49;//
        //SBUF=0xA0;//100K
        //SADDR=0xA0;
        //SADEN=0xA0;
//======================EUART======================= 
//======================EEPROM======================== 
        //EECR=0x49;//
        //EEMASK=0xA0;//100K
        //EEAR=0xA0;
        //EEDR=0xA0;
//======================EEPROM=======================           
}
//======================初始化程序=====================
//
//=====================AD转换模块16M/16=1M时钟=============
uint  SampleRelatedChannel(uchar channel,uchar VREF)
{
 //AD转换 1.2ms  	
        uchar i;
        uint TempADH,TempADL,middleval,AD_Low_Value,AD_High_Value;
   	   	AD_Low_Value=0;
   	   	AD_High_Value=0;
        middleval=0;               
        ADCR0=channel+VREF+0x03;//设定转换通道
        for(i=4;i>0;i--)//4次转换数据丢弃，为了稳定通道电压和参考电压
           {
           ADEOC=0;//启动AD转换
           while(ADEOC==0);//等待AD转换完成
           ADIF=0;//清除AD转换中断标志位     
           }
      for(i=10;i>0;i--)//10次正式转换，去掉最高和最低转换数据累加取平均值
          {
           ADEOC=0;//启动AD转换
           while(ADEOC==0);//等待AD转换完成
           ADIF=0;//清除AD转换中断标志位
           TempADL=ADRL;//转换值只有低4位有效。
           TempADL&=0x0F;//转换值只有低4位有效
           TempADH=ADRH;
           TempADH=(TempADH<<4)+TempADL;//AD转换数据12位组合到TempADH中
           if(i==10)
            {
             AD_High_Value=TempADH;
             AD_Low_Value=TempADH;
            }
           else 
            {
             if(TempADH>AD_High_Value)
               {AD_High_Value=TempADH;}
             else if(TempADH<AD_Low_Value)
               {AD_Low_Value=TempADH;}            
            }
          middleval+=TempADH;//AD数据在middleval中累加
          ClrWdt();//清看门狗
         }
         middleval=(middleval-AD_High_Value-AD_Low_Value)>>3;                  	         
         return ((uint)middleval);
}
//=====================AD转换模块16M/16=1M时钟=============
//=====================AD转换模块4M/4-1M时钟=============
uint  SampleRelatedChannel_IO_AD(uchar channel,uchar VREF)
{
 //AD转换//1mS   	
        uchar i;
        uint TempADH,TempADL,middleval,Temp;
        middleval=0;
   	   	//Temp2=0;
        //ADCR1=Vref_VDD;//设定参考电压        
        ADCR0=channel+VREF+0x03;//设定转换通道
        // for(i=4;i>0;i--)//4次转换数据丢弃，为了稳定通道电压和参考电压
           // {
           // ADEOC=0;//启动AD转换
           // while(ADEOC==0);//等待AD转换完成
           // ADIF=0;//清除AD转换中断标志位     
           // }
       for(i=10;i>0;i--)//10次正式转换，去掉最高和最低转换数据累加取平均值
           {
            ADEOC=0;//启动AD转换
            while(ADEOC==0);//等待AD转换完成
            ADIF=0;//清除AD转换中断标志位
            TempADL=ADRL;//转换值只有低4位有效。
            TempADL&=0x0F;//转换值只有低4位有效
            TempADH=ADRH;
            TempADH=(TempADH<<4)+TempADL;//AD转换数据12位组合到TempADH中
   	   	   	if(TempADH<=4095)//没有溢出进行计算
   	   	   	  {
   	   	   	   	Temp=4095-TempADH;
   	   	   	   	if(Temp>1000)//限制AD转换值，
   	   	   	   	  {
   	   	   	   	   Temp=1000; 
   	   	   	   	  }            	       	       	       	       	       	  
   	   	   	   	middleval+=Temp;//AD数据在middleval中累加    	       	       	       	  
   	   	   	  }    	       	       	       	       	       	  
            ClrWdt();//清看门狗
         }             	       	       	 
         return (middleval);
}
 //=====================AD转换模块4M/4时钟=============
////===============   1ms延时子程序开始1M主频   ===========================
void Delay1mS_1M(uint i)
{
             uchar jj;
            for(;i>0;i--)
       	    {
               for(jj=122;jj>0;jj--)
       	        {
               	 Nop();
                }
             ClrWdt();         	       	//要加上清WDT的指令
       	    }
}
//===============   1ms延时子程序开始1M主频    ===========
//======================中断程序=====================
void int_isr(void)__interrupt
{
//++++++++++++++++压栈++++++++++++++++++
       	__asm
       	  movra        	_ABuf
       	  swapar       	_PFLAG
       	  movra	       	_StatusBuf
       	__endasm;   
//++++++++++++++++压栈++++++++++++++++++
//===========键盘中断==========
   	   	if(KBIF&&KBCR7)
   	   	  {
   	   	   	KBIF=0;
   	   	   	P17D=P17D;
   	   	   	SpeedFineControlJi++;  	  
   	   	  }
   	

//===========键盘中断==========
//===========INT1中断=======================================================
         if(INT1IF)//只能下降沿中断
          {
           INT1IF=0;   	   	   
   	   	   	   
          }
//===========INT1中断=====================================================
//===========INT2中断=======================================================
         if(INT2IF)//只能下降沿中断
          {
           INT2IF=0;   	   	   
   	   	   	   
          }
//===========INT2中断=====================================================
//===========INT0中断=======================================================
         if(INT0IF)//只能下降沿中断
          {	   	   	  
           INT0IF=0;   	      
   	   	   //================设置定时器1用于延时开可控硅======================
   	   	    T1EN=0;
			if(TRIACDelayTime>6250)//上电后反馈后能回到的最低转速
			  {
			  TRIACDelayTime=6250;
			  }	 			
			if(TRIACDelayTime<500)
			  {      
			   TRIACDelayTime=500;
			  }   			
   	   	   	TRIACDelayTimeTemp=TRIACDelayTime;
   	   	   	TRIACDelayTimeTemp=(TRIACDelayTimeTemp>>8)&0x00FF;//取高8位
   	   	   	T1LOADH=TRIACDelayTimeTemp;//写高8位
   	   	   	T1CNTH=TRIACDelayTimeTemp;//写高8位
   	   	   	TRIACDelayTimeTemp=TRIACDelayTime&0x00FF;//取低8位
   	   	   	T1LOADL=TRIACDelayTimeTemp;//写低8位
   	   	   	T1CNTL=TRIACDelayTimeTemp;//写低8位   	   	   	
   	   	   	T1IF=0;//清T1中断标志位
   	   	   	T1IE=1;//开T1中断
   	   	    T1EN=1;//开始计时  	   	   	   	   	   	   	   	   
   	   	   //================设置定时器1用于延时开可控硅======================
   	   	   	INT0IE=0;//关闭过零中断  	
   	   	   //================调速检测判断================================
   	   	    if(ZeroIn)//供电正半波检测电压
   	   	   	 {
   	   	      VRAD_ON_Flag=1;
   	   	   	 }
   	   	   //================调速检测判断================================	   	   	   	
          }
//===========INT1中断=====================================================
////===========定时器0中断=======================================================
         if(T0IF)//定时25MS
          {
           T0IF=0;
   	   	   T050mSJi++;
   	   	   //=====================50MS计时粗调============
   	   	   if(T050mSJi>=4)//100MS计时
   	   	    {
   	   	   	 T050mSJi=0;   	   	   	 
   	   	   	 Error=SpeedFineControlValue-SpeedFineControlJi;
/*    	   	   	 if(RePowerOn_Flag)
   	   	   	  {
   	   	   	   	 if(SpeedFineControlJi>=(SpeedFineControlValue-10))
   	   	   	   	  {
   	   	   	   	   RePowerOn_Flag=0;	 
   	   	   	   	  }	   	   	   	  
   	   	   	  }
   	   	   	else
   	   	   	  {
   	   	   	   	if(SpeedFineControlJi<=35)//低于300RPM  
   	   	   	   	  {
   	   	   	   	   	RePowerOn_Flag=1;
   	   	   	   	  }    	   	   	   	  
   	   	   	  } */
   	   	   	SpeedFineControlJi=0;
   	   	   	TurnSpeedOn_Flag=1;	   	   	   	   	   	   	   	   	   	   	   	   	   	 
   	   	    }
   	   	   //=====================50MS计时粗调============ 	   	   
          }
////===========定时器0中断=====================================================
////===========定时器1中断=======================================================
         if(T1IF)//定时500MS
          {
           //T1IF=0;
   	   	   	TRIAC_SW_ON;//打开可控硅  
   	   	   	for(Time_Ji=30;Time_Ji>0;Time_Ji--)//204US
   	   	   	  {Nop();}   
   	   	   TRIAC_SW_OFF;//关闭可控硅	   	   	
           T1IF=0;//清T1中断标志位T1 	   	   	
   	   	   T1EN=0;//关闭T1计数
   	   	   T1IE=0;//关闭T1中断
   	   	   INT0IF=0;//清INT0中断
   	   	   INT0IE=1;//开INT0中断
          }
////===========定时器1中断=====================================================
////===========定时器2中断=======================================================
         if(T2IF)//定时100MS计时到清速度计数
          {
           T2IF=0; 	   	   	
          }
////===========定时器2中断=====================================================
//++++++++++++++++出栈++++++++++++++++++
       	__asm
       	  swapar       	_StatusBuf
       	  movra	       	_PFLAG        
       	  swapr        	 _ABuf
       	  swapar       	       _ABuf
       	__endasm;   
//++++++++++++++++出栈++++++++++++++++++                
}
//======================中断程序=====================


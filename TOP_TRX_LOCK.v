/*
202507 TX_CHIP
*/

module TOP_TRX_LOCK
(
	input			CLK				,
	input			RST_N			,
	
	input			RS232_RX		,
	output			RS232_TX		,
	
	output			RS232_TX_FREQ	,
	input			RS232_RX_FREQ	,
	
	// output			RS232_TX_DDR	,
	// input			RS232_RX_DDR	,
	
	output			LED1			,
	output			LED2            ,
	
	
	/**TX**/
	output			DVDD_SPI_EN		,
	output			DVDD_EN			,
	output			AVDD_RF_EN		,
	output			AVDD_GM_SSX3_EN	,
	output			AVDD_GM_SPLL_EN	,
	output			AVDD_VCO_EN	,
	output			RST_N_CHIP		,//芯片复位
	
	output			SPI_AD		,//模拟与数字SPI切换
	
	output			SPI_CS		,
	output			SPI_CLK		,
	output			SPI_MOSI	,
	input			SPI_MISO	,

	input			FSK_SIG		,
	
	//1258
	output   reg  	ADS1258_CLK1	,	 	
    output        	ADS1258_RESET1	,	   
    output        	ADS1258_START1	,	   
    output        	ADS1258_CS1		,	      
    output        	ADS1258_SCLK1	,       
    output        	ADS1258_DIN1	,        
    input         	ADS1258_DOU1	,        
    input         	ADS1258_DRDY1	,
	
	output 			DAC_CS			,
	output 			DAC_SCK         ,
	output 			DAC_MOSI		,
	
	output 			DAC_CS_FSK			,
	output 			DAC_SCK_FSK         ,
	output 			DAC_MOSI_FSK		,
	
	
	output			ADS117_RESET	,
	output 			ADS117_START 	,
	output			ADS117_CLK		,
	output 			ADS117_CS       ,
	output 			ADS117_SCLK     ,
	input 			ADS117_SDO	    ,
	output 			ADS117_SDI	    ,
	input 			ADS117_DRDY_N	,
	
	output			trig_sig		
	
	
		//Inouts
	// inout [15:0]       		ddr3_dq,
	// inout [1:0]        		ddr3_dqs_n,
	// inout [1:0]        		ddr3_dqs_p,
	//Outputs
	// output [12:0]     		ddr3_addr,
	// output [2:0]        	ddr3_ba,
	// output            		ddr3_ras_n,
	// output            		ddr3_cas_n,
	// output            		ddr3_we_n,
	// output            		ddr3_reset_n,
	// output [0:0]       		ddr3_ck_p,
	// output [0:0]       		ddr3_ck_n,
	// output [0:0]       		ddr3_cke,
	// output [0:0]        	ddr3_cs_n,
	// output [1:0]     		ddr3_dm,
	// output [0:0]       		ddr3_odt
	
	
);


wire   A_SPI_TRIG;
wire   A_SPI_CLK;
wire   A_SPI_DATA;
wire   A_SPI_SDO;

wire   D_SPI_CS;
wire   D_SPI_CLK;
wire   D_SPI_MOSI;
wire   D_SPI_MISO;

assign	SPI_CS		= SPI_AD == 1 ? A_SPI_TRIG:D_SPI_CS		;
assign	SPI_CLK		= SPI_AD == 1 ? A_SPI_CLK :D_SPI_CLK	;
assign  SPI_MOSI	= SPI_AD == 1 ? A_SPI_DATA:D_SPI_MOSI	;
assign  trig_sig	= FSK_SIG;



wire    [15:0]DAC_FSK_1		;
wire    [15:0]DAC_FSK_2		;
wire    [15:0]DAC_FSK_3		;
wire    [15:0]DAC_FSK_4		;
wire    [15:0]DAC_FSK_5		;
wire    [15:0]DAC_FSK_6		;
							
wire    [15:0]DAC_FSK_OUT	;


wire       [23: 0]      AIN_1258_1   ;
wire       [23: 0]      AIN_1258_2   ;
wire       [23: 0]      AIN_1258_3   ;
wire       [23: 0]      AIN_1258_4   ;
wire       [23: 0]      AIN_1258_5   ;
wire       [23: 0]      AIN_1258_6   ;
wire       [23: 0]      AIN_1258_7   ;
wire       [23: 0]      AIN_1258_8   ;
wire       [23: 0]      AIN_1258_9   ;
wire       [23: 0]      AIN_1258_10  ;
wire       [23: 0]      AIN_1258_11  ;
wire       [23: 0]      AIN_1258_12  ;
wire       [23: 0]      AIN_1258_13  ;
wire       [23: 0]      AIN_1258_14  ;
wire       [23: 0]      AIN_1258_15  ;
wire       [23: 0]      AIN_1258_16  ;
wire       [23: 0]      GAIN_1258    ;
wire       [23: 0]      REF_1258     ;



wire   [214:0]  tx_data_rec;
wire   [214:0]  tx_out_data;
wire   tx_out_data_val;
wire   			TX_ANALOG_INITIAL_DONE;

wire  [31:0]   	TX_DATA;
wire    		TX_DATA_VAL;

wire  [31:0]   	TX_DATA_BACK;
wire    		TX_DATA_BACK_VAL;

wire 	send_done;
wire	RST_N_CHIP;

wire 	DTC_EN;		
wire 	DTC_SW;		
wire	FSK_EN_O;

wire    	DDR_CLK				;
wire 		start_sig			;
wire [31:0] data_th				;
wire [15:0]	adc_out_dat			;
wire		adc_out_dat_vld		;

	
wire [ 7:0]	SEL_MODEL			;
wire[15:0]	SWEEP_CNT			;
								
wire [23:0] N1					;					
wire [23:0] N2					;					
wire [23:0] N3					;
wire [15:0] DAC_DAT				;


wire [15:0] dat_data_selin		;
wire [15:0]	ads117_data 		;
wire 		ads117_vld  		;
wire [15:0] dac_dat				;

wire [31:0] phase_delay			;	
wire [ 7:0] PID_I				;	
wire [ 7:0] PID_P				;
wire [ 7:0] PID_P4				;
wire [ 7:0] PID_P6				;	
wire [23:0] DATA_CNT			;	
wire		OPEN_LOOP			;
wire		SWEEP_TRIG			;
wire [15:0] data_delay			;
wire 		data_trig			;
wire [31:0] data_1				;
wire [31:0] data_2				;
wire [31:0] data_3				;
wire 		OCXO_POLARITY		;


assign   dat_data_selin = (OPEN_LOOP == 1'b0) ?  dac_dat:DAC_DAT;

always@(posedge CLK_10M or negedge RST_N)
	if(!RST_N)
		begin
			ADS1258_CLK1 <= 1'b0;
		end
	else
		begin
			ADS1258_CLK1 <= ~ADS1258_CLK1;
		end

/***UART****/
UART_IN  U_UART_IN//芯片控制串口
(
	.CLKIN				(CLK				),
	.RSTIN				(!RST_N				),
						
	.RS232_TX			(RS232_TX			),
	.RS232_RX			(RS232_RX			),
	.AIN_1258_1	        ( AIN_1258_1	  	),
	.AIN_1258_2	        ( AIN_1258_2	  	),
	.AIN_1258_3	        ( AIN_1258_3	  	),
	.AIN_1258_4	        ( AIN_1258_4	  	),
	.AIN_1258_5	        ( AIN_1258_5	  	),
	.AIN_1258_6	        ( AIN_1258_6	  	),
	.AIN_1258_7	        ( AIN_1258_7	  	),
	.AIN_1258_8	        ( AIN_1258_8	  	),
	.AIN_1258_9	        ( AIN_1258_9	  	),
	.AIN_1258_10	    ( AIN_1258_10	  	),
	.AIN_1258_11	    ( AIN_1258_11	  	),	
	.AIN_1258_12	    ( AIN_1258_12	  	),
	.AIN_1258_13	    ( AIN_1258_13	  	),
	.AIN_1258_14	    ( AIN_1258_14	  	),		
	.AIN_1258_15	    ( AIN_1258_15	  	),		
	.AIN_1258_16	    ( AIN_1258_16	  	),	
	.GAIN_1258          ( GAIN_1258	      	),
    .REF_1258           ( REF_1258        	),

	.data_trig			(data_trig			),
	.SWEEP_TRIG			(SWEEP_TRIG			),
	.SWEEP_CNT			(SWEEP_CNT		),
	.TX_ANALOG_INITIAL_DONE		(TX_ANALOG_INITIAL_DONE		),

	.DTC_EN_O			(DTC_EN				),
	.DTC_SW_O			(DTC_SW				),
	.FSK_EN_O			(FSK_EN_O			),
	.send_done			(send_done			),
	.tx_out_data		(tx_out_data		),
	.tx_out_data_val	(tx_out_data_val	),
	
	.tx_data_rec		(tx_data_rec		),

	.TX_SPI_AD			(SPI_AD				),//TX_SPI_AD
	.RST_N_CHIP			(RST_N_CHIP			),
	.TX_REC_DATA		(TX_DATA_BACK		),
	.TX_REC_VAL			(TX_DATA_BACK_VAL	),
						
	.TX_SEND_DATA		(TX_DATA			),
	.TX_SEND_DATA_VAL	(TX_DATA_VAL		)
	
	
);
UART_IN_FREQ UART_IN_FREQ//频率控制串口
(
	.CLKIN				(CLK			),
	.RSTIN				(!RST_N			),
						
	.RS232_TX			(RS232_TX_FREQ		),
	.RS232_RX			(RS232_RX_FREQ		),


	.DAC_FSK_1		(DAC_FSK_1),
	.DAC_FSK_2		(DAC_FSK_2),
	.DAC_FSK_3		(DAC_FSK_3),
	.DAC_FSK_4		(DAC_FSK_4),
	.DAC_FSK_5		(DAC_FSK_5),
	.DAC_FSK_6		(DAC_FSK_6),

	
	.SEL_MODEL			(SEL_MODEL		),//0001-SINGLE_FREQ,0010-2FSK,0100-4FSK,1000-SWEEP
	
	.SWEEP_TRIG			(SWEEP_TRIG		),
	.SWEEP_CNT			(SWEEP_CNT		),

	.DAC_DAT			(DAC_DAT		),	
	.OPEN_LOOP			(OPEN_LOOP		),
	.OCXO_POLARITY		(OCXO_POLARITY	),
	.dat_data_selin		(dat_data_selin	),
	
	.N1					(N1				),
	.N2					(N2				),
	.N3					(N3				),

	.data_delay			(data_delay		),
	.phase_delay		(phase_delay	),
	.PID_P				(PID_P			),
	.PID_P4				(PID_P4			),
	.PID_P6				(PID_P6			),
	.PID_I				(PID_I			),	
	.DATA_CNT			(DATA_CNT		),
	.data_trig			(data_trig		),
	.data_1				(data_1			),
	.data_2				(data_2			),
	.data_3				(data_3			)
);

/***TX_CONTROL****/
tx_init	u_tx_init
(
	.clk				(CLK_10M			),
	.rst				(!RST_N				),
	
	.clk_100			(CLK				),
	.en_config			(1'b1				),
	
	.config_data		(tx_out_data		),
	.config_data_vld	(tx_out_data_val	),
	.send_done			(send_done			),
	
	.tx_data_rec		(tx_data_rec		),
	
	
	.TX_ANALOG_INITIAL_DONE		(TX_ANALOG_INITIAL_DONE		),
	
	.TX_SPI_TRIG  		(A_SPI_TRIG			),
	.TX_SPI_SCLK  		(A_SPI_CLK			),
	.TX_SPI_SDI   		(A_SPI_DATA			),
	.TX_SPI_SDO   		(~SPI_MISO			),
	
	.TX_DVDD_SPI_EN  	(DVDD_SPI_EN		),
    .TX_DVDD_EN     	(DVDD_EN			),//TX_DVDD_EN
	.TX_AVDD_RF_EN      (AVDD_RF_EN			),
	.TX_AVDD_GM_SSX3_EN	(AVDD_GM_SSX3_EN	),
	.TX_AVDD_GM_SPLL_EN	(AVDD_GM_SPLL_EN	),
	.AVDD_VCO_EN		(AVDD_VCO_EN		)
);

TX_CTRL  TX_D_CTRL//TX数字SPI控制
(
	.clk				(CLK				),
	.rst				(RST_N				),
						
	.SEND_DATA_IN		(TX_DATA			),
	.SEND_VAL			(TX_DATA_VAL		),
	.REC_DATA_OUT		(TX_DATA_BACK		),
	.REC_VAL			(TX_DATA_BACK_VAL	),
	
	.TX_RST_N_CHIP		(RST_N_CHIP  	),
	
	.cs					(D_SPI_CS			),
	.sck				(D_SPI_CLK			),
	.mosi				(D_SPI_MOSI			),
	.miso				(~SPI_MISO		)
);
    


/*************/
LED_FLIP  U_LED_FLIP
(
	.clk				(CLK				),//100MHz
	.rst				(RST_N				),
	.LED1				(LED1				),//1s 
	.LED2				(LED2				) //0.5s
);

wire   CLK_10M;

FREQ_DIV  U_FREQ_DIV
(
	.clk				(CLK				),
	.rst				(RST_N				),
	.freq				(CLK_10M			)
);


//1258
ADS1258_Ctrl u0_ADS1258_Ctrl
(  
	.clkin			    ( CLK		  		),
	.rstin			    ( !RST_N      		),
	.ads1258reset	    ( ADS1258_RESET1  	),
	.ads1258start	    ( ADS1258_START1  	),
	.ads1258cs		    ( ADS1258_CS1	  	),
	.ads1258sclk	    ( ADS1258_SCLK1   	),
	.ads1258din		    ( ADS1258_DIN1    	),	
	.ads1258dout	    ( ADS1258_DOU1    	),
	.ads1258drdy	    ( ADS1258_DRDY1   	),
	.AIN_1258_1	        ( AIN_1258_1	  	),
	.AIN_1258_2	        ( AIN_1258_2	  	),
	.AIN_1258_3	        ( AIN_1258_3	  	),
	.AIN_1258_4	        ( AIN_1258_4	  	),
	.AIN_1258_5	        ( AIN_1258_5	  	),
	.AIN_1258_6	        ( AIN_1258_6	  	),
	.AIN_1258_7	        ( AIN_1258_7	  	),
	.AIN_1258_8	        ( AIN_1258_8	  	),
	.AIN_1258_9	        ( AIN_1258_9	  	),
	.AIN_1258_10	    ( AIN_1258_10	  	),
	.AIN_1258_11	    ( AIN_1258_11	  	),	
	.AIN_1258_12	    ( AIN_1258_12	  	),
	.AIN_1258_13	    ( AIN_1258_13	  	),
	.AIN_1258_14	    ( AIN_1258_14	  	),		
	.AIN_1258_15	    ( AIN_1258_15	  	),		
	.AIN_1258_16	    ( AIN_1258_16	  	),	
	.GAIN_1258          ( GAIN_1258	      	),
    .REF_1258           ( REF_1258        	)
);


clk_wiz_0  clk_wiz_0
 (
  // Clock out ports
.clk_out1				(ADS117_CLK		),
.clk_out2				(		),
 // Clock in ports
.clk_in1				(CLK			)

 );

ads117_reset_ctrl  u_ads117_reset_ctrl
(
   .clk					(CLK			),        // 100MHz 鏃堕挿
   .rst_n				(RST_N			),        // 寮傛澶嶄綅锛岄珮鏈夋晥
   .ads117rest			(!ADS117_RESET	)	       
);
ads117_top
(
	.clk_100m		(CLK			),
	.rst			(!RST_N			),
					
	.ADS117_START	(ADS117_START	), 				
					
	.ADS117_CS   	(ADS117_CS		), 			
	.ADS117_SCLK	(ADS117_SCLK	), 			
	.ADS117_SDO		(ADS117_SDO		), 			
	.ADS117_SDI		(ADS117_SDI		), 			
	.ADS117_DRDY_N	(ADS117_DRDY_N	), 		
	.re_config		(1'b1),
					
	.ads117_data 	(ads117_data	),
	.ads117_vld		(ads117_vld		)
);
FREQ_CTRL  FREQ_CTRL
(
    .clk			(CLK			),            // 100 MHz 时钟
    .rst_n			(RST_N			),          // 低有效复使
				
    //.adc_drdy		(ADS117_DRDY_N	),       // ADC 数据就绪＿100 kHz＿
    .adc_data		(ads117_data	),       // ADC 原始数据
    .adc_data_vld	(ads117_vld		),   // 数据有效
	.FSK_SIG		(FSK_SIG		),//dtc  //(FSK_SIG		),VCO
	.data_delay		(data_delay		),
	.N1				(N1				),
	.N2				(N2				),
	.N3				(N3				),
	.PID_P			(PID_P			),
	.PID_P4			(PID_P4			),
	.PID_P6			(PID_P6			),
	.PID_I			(PID_I			),	
	.DATA_CNT		(DATA_CNT		),
	.SEL_MODEL		(SEL_MODEL		),
	.OPEN_LOOP		(OPEN_LOOP		),
	.OCXO_POLARITY	(OCXO_POLARITY	),
	
	.DAC_FSK_1		(DAC_FSK_1),
	.DAC_FSK_2		(DAC_FSK_2),
	.DAC_FSK_3		(DAC_FSK_3),
	.DAC_FSK_4		(DAC_FSK_4),
	.DAC_FSK_5		(DAC_FSK_5),
	.DAC_FSK_6		(DAC_FSK_6),

	.DAC_FSK_OUT	(DAC_FSK_OUT),
	.phase_delay	(phase_delay	),
	
	.DTC_EN			(DTC_EN			),
	.DTC_SW			(DTC_SW			),
	.FSK_EN_O		(FSK_EN_O		),
	.dac_val		(dac_dat		),           
	.data_trig		(data_trig		),		
	.data_1			(data_1			),			
	.data_2			(data_2			),			
	.data_3			(data_3			)
);

DAC5683 DAC5683
(
	.clk			(CLK			),
	.rst_n			(RST_N			),
	.data			(dat_data_selin),//(16'd43253	),
					
	.CS				(DAC_CS			),
	.SCK			(DAC_SCK 		),
	.MOSI	    	(DAC_MOSI		)
);     

DAC5683 DAC5683_FSK
(
	.clk			(CLK			),
	.rst_n			(RST_N			),
	.data			({1'b0,DAC_FSK_OUT[15:1]}),
					
	.CS				(DAC_CS_FSK			),
	.SCK			(DAC_SCK_FSK 		),
	.MOSI	    	(DAC_MOSI_FSK		)
);
	
/////////////////////////////////////DDR
// UART_IN_DDR  U_UART_IN_DDR
// (
	// .CLKIN				(CLK			),
	// .RSTIN				(!RST_N			),
						
	// .RS232_TX			(RS232_TX_DDR		),
	// .RS232_RX			(RS232_RX_DDR		),

	// .start_sig			(start_sig		),
	// .data_th			(data_th		),
	// .adc_out_dat		(adc_out_dat	),
	// .adc_out_dat_vld	(adc_out_dat_vld)	
// );

// ddr_fifo ddr_fifo
// (
	// .DDR_CLK				(DDR_CLK		),
	// .RST_N					(RST_N),

	
	// .adc_data				(ads117_data	),
	// .adc_data_vld			(ads117_vld		),
	//Inouts									
	// .ddr3_dq				(ddr3_dq	),		
	// .ddr3_dqs_n				(ddr3_dqs_n	),		
	// .ddr3_dqs_p				(ddr3_dqs_p	),		
	//Outputs									
	// .ddr3_addr				(ddr3_addr		),	
	// .ddr3_ba				(ddr3_ba		),	
	// .ddr3_ras_n				(ddr3_ras_n		),	
	// .ddr3_cas_n				(ddr3_cas_n		),	
	// .ddr3_we_n				(ddr3_we_n		),	
	// .ddr3_reset_n			(ddr3_reset_n	),	
	// .ddr3_ck_p				(ddr3_ck_p		),	
	// .ddr3_ck_n				(ddr3_ck_n		),	
	// .ddr3_cke				(ddr3_cke		),	
	// .ddr3_cs_n				(ddr3_cs_n		),	
	// .ddr3_dm				(ddr3_dm		),	
	// .ddr3_odt				(ddr3_odt		),	
	
	
	// .start_sig				(start_sig		),
	// .data_th				(data_th		),
	
	// .adc_out_dat			(adc_out_dat	),
	// .adc_out_dat_vld		(adc_out_dat_vld)	
	
// );
endmodule



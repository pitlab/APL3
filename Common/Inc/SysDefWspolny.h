#ifndef UNIA8_32
#define UNIA8_32
typedef union 		//unia do konwersji między danymi 32, 16 i 8 bit
{
	float daneFloat;
	uint32_t dane32;
	uint16_t dane16[2];
	uint8_t dane8[4];
} unia8_32_t;
#endif

#define TESTY		//włacz testowanie algorytmów, można wyłaczyć dla _nieświadowego_ końcowego użytkownika
#define LICZBA_ODCINKOW_CZASU	20			//liczba odcinków czasu na jakie jest dzielony czas pełnego obiegu pętli głównej

//flagi inicjalizacji sprzętu CM4
#define INIT_WYKR_MTK			0x00000001
#define INIT_WYKR_UBLOX			0x00000002
#define INIT_GNSS1_GOTOWY		0x00000004
#define INIT_GNSS2_GOTOWY		0x00000008
#define INIT_MS5611				0x00000010
#define INIT_BMP581				0x00000020
#define INIT_ICM42688			0x00000040
#define INIT_LSM6DSV			0x00000080
#define INIT_MMC34160			0x00000100
#define INIT_IIS2MDC			0x00000200
#define INIT_ND130				0x00000400
#define INIT_MS4525				0x00000800
#define INIT_P0_MS5611			0x00001000	//ustawiono ciśnienie P0 dla czujnika 1
#define INIT_P0_BMP851			0x00002000	//ustawiono ciśnienie P0 dla czujnika 2
#define INIT_P0_ND140			0x00004000	//wyzerowano prędkość dla ND130
#define INIT_P0_MS4525			0x00008000	//wyzerowano prędkość dla MS4525
#define INIT_TRWA_KAL_ZYRO_ZIM	0x00010000	//trwa kalibracja zera żyroskopu na zimno
#define INIT_TRWA_KAL_ZYRO_POK	0x00020000	//trwa kalibracja zera żyroskopu w temp. pokojowej
#define INIT_TRWA_KAL_ZYRO_GOR	0x00040000	//trwa kalibracja zera żyroskopu na gorąco
#define INIT_WYK_KAL_WZM_ZYRO	0x00080000	//wykonano kalibrację wzmocnienia żyroskopu w danej osi
#define INIT_KALMAN_WYSOKOSCI	0x00100000	//zainicjowano filtr Kalmana wysokości  danymi z czujników
#define INIT_BMP585				0x00200000
#define INIT_P0_BMP855			0x00400000	//ustawiono ciśnienie P0 dla czujnika 2
#define INIT_VL53L1				0x00800000	//inicjalizacja lidara
#define INIT_HMC5883			0x01000000
#define INIT_INA219				0x02000000	//czujnik prądu INA219
#define INIT_INA226				0x04000000	//czujnik prądu INA226
#define INIT_KALMAN_KATOW		0x08000000	//EKF estymacji kątów
#define INIT_KALMAN_KAL_MAGN	0x10000000	//filtr Kalmana kalibracji magnetometrów
#define INIT_LIDAR_BENEWAKE		0x20000000	//lidar BenewakeTF02-PRO
#define INIT_CROSSFIRE1			0x40000000


#define RAD2DEG				(180/M_PI)
#define DEG2RAD				(M_PI/180)
#define KELVIN				273.15f
#define AKCEL1G				9.80665f			//przelicznik z [g] na [m/s^2]
#define NOMINALNE_MAGN		50.582f			//nominalna wartość natężenia pola magnetycznego w mikroTeslach dla Polski centralnej. Źródło: https://www.magnetic-declination.com/ oraz https://www.ncei.noaa.gov/sites/g/files/anmtlf171/files/inline-images/F.jpg
#define INKLINACJA_MAG		(68.35f * DEG2RAD)	//inklinacja magnetyczna w radianach. Źródło: https://www.magnetic-declination.com/ lub https://www.ncei.noaa.gov/sites/g/files/anmtlf171/files/inline-images/I.jpg
#define DEKLINACJA_MAG		(7.017f * DEG2RAD)	//deklinacja magnetyczna w radianach. Źródło: https://www.magnetic-declination.com/ lub https://www.ncei.noaa.gov/sites/g/files/anmtlf171/files/inline-images/D.jpg
#define PROMIEN_ZIEMI		6371008.77f			//promień Ziemi w metrach
#define CISNIENIE_QNE		101325.0f			//ciśnienie standardowe [Pa]

#define OKRES_PETLI_GLOWNEJ	5e-4	//czas obiegu pętli głównej programu autopilota [sekund]
#define KANALY_WYJSC_RC		16	//liczba sterowanych kanałów wyjściowych RC
#define KANALY_ODB_RC		16	//liczba odbieranych kanałów na każdym z dwu wejść odbiorników RC
#define KANALY_MIKSERA		8	//liczba kanałów wyjściowych, które mogą wchodzić do miksera
#define KANALY_FUNKCYJNE	(KANALY_ODB_RC - LICZBA_DRAZKOW)	//liczba kanałów mogących uruchamiać funkcje autopilota
#define LICZBA_DRAZKOW		4	//liczba regulatorów które mają wartość zadaną ustawianą drążkami aparatury

//#define PPM10BIT	//tradycyjne wysterowanie w mikrosekundach z zakresu 1000-2000 z neutrum na 1500 i kroku 1000ns
#define PPM11BIT	//sterowanie PWM serwami i regulatorami w trybie rozszerzonym o dynamice 11 bitów odpowiadajace wspólczesnym protokołom

#ifdef PPM10BIT	//tradycyjne wysterowanie w mikrosekundach z zakresu 1000-2000 z neutrum na 1500 i kroku 1000ns
//przelicznik liczby mikrosekund sygnału PPM na 1 procent wysterowania kanału RC
#define PPM1PROC_UNI   8       //1% = 8us unipolarnie, 0%=1,1us 100%=1,9us
#define PPM1PROC_BIP   4       //1% = 4us bipolarnie, -100%=1,1us 0%=1,5us +100%=1,9us

//czasy impulsów PPM dla założenia że 1% to 4us
#define PPM_MIN			1000    //wartość minimalna sygnału -125%
#define PPM_M100    	1100    //-100%
#define PPM_M90     	1140    //-90%
#define PPM_JALOWY  	1200    //obroty jałowe silników
#define PPM_M75     	1200    //-75%
#define PPM_M50     	1300    //-50%
#define PPM_M25     	1400    //-25%
#define PPM_M20     	1420    //-20%
#define PPM_NEUTR   	1500    //neutrum 1500us
#define PPM_P20     	1580    //+20%
#define PPM_P25     	1600    //+25%
#define PPM_P50     	1700    //+50%
#define PPM_P75     	1800    //+75%
#define PPM_P90     	1860    //+90%
#define PPM_P100    	1900    //+100%
#define PPM_MAX			2000    //wartość maksymalna sygnału +125%

#define OKRES_PWM		2500	//okres kanału PWM w mikrosekundach
#define PRZERWA_PPM		3000	//przerwa między paczkami impulsów PPM odbiornika RC
//#define PPM_SPACE   	20     	//odstęp między kolejnymi impulsami PPM [us]

#else 	//poszerzony zakres o dynamice 11 bitów pomiędzy wartościami 2000-4000 z neutrum w 3000 i kroku 500ns

//przelicznik liczby mikrosekund sygnału PPM na 1 procent wysterowania kanału RC
#define PPM1PROC_UNI	16       //1% unipolarnie (gaz)
#define PPM1PROC_BIP	8       //1%  bipolarnie

//definicje zakresów sygnału wejściowego RC
/*#define WE_RC_MIN		0    	//wartość minimalna sygnału -125%
#define WE_RC_M100    	200    //-100%
#define WE_RC_M90     	280    //-90%
#define WE_RC_M75     	400    //-75%
#define WE_RC_M50     	600    //-50%
#define WE_RC_M25     	800    //-25%
#define WE_RC_M20     	840    //-20%
#define WE_RC_NEUTR   	1000    //neutrum
#define WE_RC_P20     	1160    //+20%
#define WE_RC_P25     	1200    //+25%
#define WE_RC_P50     	1400    //+50%
#define WE_RC_P75     	1600    //+75%
#define WE_RC_P90     	1720    //+90%
#define WE_RC_P100    	1800    //+100%
#define WE_RC_MAX		2000    //wartość maksymalna sygnału +125%
#define WE_RC_HISTEREZA	10		//histereza do badania stanu przełacznika */

#define WE_RC_MIN		0    	//wartość minimalna sygnału -125%
#define WE_RC_M100    	199    //-100%
#define WE_RC_M90     	279    //-90%
#define WE_RC_M75     	399    //-75%
#define WE_RC_M50     	599    //-50%
#define WE_RC_M25     	799    //-25%
#define WE_RC_M20     	839    //-20%
#define WE_RC_NEUTR   	999    //neutrum
#define WE_RC_P20     	1159    //+20%
#define WE_RC_P25     	1199    //+25%
#define WE_RC_P50     	1399    //+50%
#define WE_RC_P75     	1599    //+75%
#define WE_RC_P90     	1719    //+90%
#define WE_RC_P100    	1799    //+100%
#define WE_RC_MAX		1999    //wartość maksymalna sygnału +125%
#define WE_RC_HISTEREZA	10		//histereza do badania stanu przełacznika

//czasy impulsów PPM dla założenia że 1% to PPM1PROC_BIP jednostek
#define PPM_MIN			2000    //wartość minimalna sygnału -125%
#define PPM_M100    	2200    //-100%
#define PPM_M90     	2280    //-90%
#define PPM_JALOWY  	2400    //obroty jałowe silników
#define PPM_M75     	2400    //-75%
#define PPM_M50     	2600    //-50%
#define PPM_M25     	2800    //-25%
#define PPM_M20     	2840    //-20%
#define PPM_NEUTR   	3000    //neutrum 1500us
#define PPM_P20     	3160    //+20%
#define PPM_P25     	3200    //+25%
#define PPM_P50     	3400    //+50%
#define PPM_P75     	3600    //+75%
#define PPM_P90     	3720    //+90%
#define PPM_P100    	3800    //+100%
#define PPM_MAX			4000    //wartość maksymalna sygnału +125%

#define OKRES_PWM		5000	//okres kanału PWM 2,5ms w krokach 500ns
#define PRZERWA_PPM		3000	//przerwa między paczkami impulsów PPM odbiornika RC
#endif

//definicje żródła sygnału z odbiorników RC
#define ODB_RC1			1	//pobieramy dane z odbiornika 1
#define ODB_RC2			2	//pobieramy dane z odbiornika 2
#define ODB_OBA			3	//pobieramy dane z obu odbiorników po przeprowadzonej dywersyfikacji

//definicje typów sygnału z odbiornika RC w konfiguracji FRAM FAU_KONF_ODB_RC
#define ODB_RC_CPPM		0
#define ODB_RC_SBUS		1
#define ODB_RC_SRSF		2	//crossfire

#define MASKA_TYPU_RC1	0x0F	//te bity definiują rodzaj sygnału z odbiornika RC1
#define MASKA_TYPU_RC2	0xF0	//te bity definiują rodzaj sygnału z odbiornika RC2

//definicje typów sygnału wyjściowego RC dla serw i regulatorów silników.
//Bit 3 oznacza protokół DShot, bit 2 oznacza PWM. Dzięki temu sprawdzając 1 bit można ustawić konfiguracje dla całej grupy protokołów
#define SERWO_IO		0	//wyjście skonfigurowane jako wjściowy port IO do debugowania algorytmów
#define SERWO_SBUS		1	//wyjście S-Bus
#define SERWO_ANALOG	2	//wyjście ADC
#define SERWO_ALTER		3	//fukcja alternatywna

#define SERWO_PWMXXX	4	//bit użycia dowolnego PWM
#define SERWO_PWM50		4	//wyjście PWM 50Hz
#define SERWO_PWM100	5	//wyjście PWM 100Hz
#define SERWO_PWM200	6	//wyjście PWM 200Hz
#define SERWO_PWM400	7	//wyjście PWM 400Hz

#define SERWO_DSHOTXXX	8	//bit użycia dowolnego DShot
#define SERWO_DSHOT150	8	//wyjście DShot150
#define SERWO_DSHOT300	9	//wyjście DShot300
#define SERWO_DSHOT600	10	//wyjście DShot300
#define SERWO_DSHOT1200	11	//wyjście DShot1200

#define SERWO_WS281X	12	//wyjscie sterujące LED

//definicje numerów kanałów sygnału wyjściowego
#define KANAL_RC1	0
#define KANAL_RC2	1
#define KANAL_RC3	2
#define KANAL_RC4	3
#define KANAL_RC5	4
#define KANAL_RC6	5
#define KANAL_RC7	6
#define KANAL_RC8	7
#define KANAL_RC916	8	//kanały 9..16

//stany 3-położeniowych przełaczników na kanałach 5, 6 i 7
#define RC_PRZEL_MIN 0	//minus 100%
#define RC_PRZEL_M50 1	//minus 50%
#define RC_PRZEL_NEU 2	//neutrum kanału
#define RC_PRZEL_P50 3	//plus 50%
#define RC_PRZEL_PLU 4	//plus 100%

#define NORMA_SYGNALU	100.0f		//do tej wartosci sa normalizowane wejścia RC, wyjścia regualtorów PID

//definicje funkcji uruchamianych rozszerzonymi kanałami RC przechowywane w zmiennej chFunkcjaMinKanaluRC[] i chFunkcjaMaxKanaluRC[]
#define FRC_NIE_TOB_NIC			0
#define FRC_WLACZ_OD1			1	//aktywuj wyjście otwarty dren 1 sterowanie przez CM7
#define FRC_WLACZ_OD2			2	//aktywuj wyjście otwarty dren 2 sterowanie przez CM7
#define FRC_STROJ_PID_PARAM1	3	//kanał służy do zmiany wybranego parametru 1 regulatorów PID
#define FRC_STROJ_PID_PARAM2	4	//kanał służy do zmiany wybranego parametru 2 regulatorów PID
#define FRC_MOW_WYSOKOSC		5	//mów komunikat o wysokości
#define FRC_MOW_NAPIECIE		6
#define FRC_MOW_TEMPERAT		7
#define FRC_MOW_PREDKOSC		8
#define FRC_MOW_KIERUNEK		9
#define LICZBA_FUNKCJI_RC		10	//liczba dostępnych funkcji


//definicje funkcji realizowanych przez kanały wyjściowe RC przechowywane w zmiennej chFunkcjaSerwa[]
#define FWYRC_SILNIK1			0	//steruj silnikiem 1
#define FWYRC_SILNIK2			1
#define FWYRC_SILNIK3			2
#define FWYRC_SILNIK4			3
#define FWYRC_SILNIK5			4
#define FWYRC_SILNIK6			5
#define FWYRC_SILNIK7			6
#define FWYRC_SILNIK8			7
#define FWYRC_WE_RC1			8
#define FWYRC_WE_RC2			9
#define FWYRC_WE_RC3			10
#define FWYRC_WE_RC4			11
#define FWYRC_WE_RC5			12
#define FWYRC_WE_RC6			13
#define FWYRC_WE_RC7			14
#define FWYRC_WE_RC8			15
#define FWYRC_WE_RC9			16
#define FWYRC_WE_RC10			17
#define FWYRC_WE_RC11			18
#define FWYRC_WE_RC12			19
#define FWYRC_WE_RC13			20
#define FWYRC_WE_RC14			21
#define FWYRC_WE_RC15			22
#define FWYRC_WE_RC16			23
#define LICZBA_FUNKCJI_KANALOW_WYJSCIOWYCH_RC	24	//liczba dostępnych funkcji realizowanych przez kanały wyjsciowe RC



//definicje funkcji silnika
#define FSIL_NAPED				0	//normalna praca silnika jako napęd
#define FSIL_AN_DRGAN			1	//dane do silników pochodzą z analizatora drgań w rdzeniu CM7. Wytyczne do ich obliczenia są przekazywane przez strukturę unię uRozne
#define FSIL_ZATRZYMANY			2	//silnik jest zatrzymany
#define FSIL_IDENTYFIKACJA		3	//trwa identyfikacja silnika, kręć kolejnymi silnikami z zadanym wysterowaniem przez zadany czas

//definicje strojonych parametrów regulatorów PID
#define STRP_NIC				0	//strojenie wyłączone
#define STRP_KATA_PRZE_KP		1	//strojenie wzmocnienia w regulatorze przechylenia
#define STRP_KATA_PRZE_KI		2	//strojenie członu całkujacego w regulatorze przechylenia
#define STRP_KATA_PRZE_KD		3	//strojenie członu różniczkującego w regulatorze przechylenia
#define STRP_KATA_PRZE_KW		4	//strojenie wzmocnienia akcji wyprzedzającej
#define STRP_KATA_PRZE_FD		5	//Strojenie filtra sygnału różniczkowanego
#define STRP_KATA_PRZE_FWZ		6	//Strojenie filtra wartości zadanej
#define STRP_KATA_PRZE_FWE		7	//Strojenie filtra wartości wejściowej
#define STRP_PRED_PRZE_KP		8	//strojenie wzmocnienia w regulatorze prędkości kątowej przechylenia
#define STRP_PRED_PRZE_KI		9	//strojenie członu całkujacego w regulatorze prędkości kątowej przechylenia
#define STRP_PRED_PRZE_KD		10	//strojenie członu różniczkującego w regulatorze prędkości kątowej przechylenia
#define STRP_PRED_PRZE_KW		11	//strojenie wzmocnienia akcji wyprzedzającej
#define STRP_PRED_PRZE_FD		12	//Strojenie filtra sygnału różniczkowanego
#define STRP_PRED_PRZE_FWZ		13	//Strojenie filtra wartości zadanej
#define STRP_PRED_PRZE_FWE		14	//Strojenie filtra wartości wejściowej

#define STRP_KATA_POCH_KP		15	//strojenie wzmocnienia w regulatorze pochylenia
#define STRP_KATA_POCH_KI		16	//strojenie członu całkujacego w regulatorze pochylenia
#define STRP_KATA_POCH_KD		17	//strojenie członu różniczkującego w regulatorze pochylenia
#define STRP_KATA_POCH_KW		18	//strojenie wzmocnienia akcji wyprzedzającej
#define STRP_KATA_POCH_FD		19	//Strojenie filtra sygnału różniczkowanego
#define STRP_KATA_POCH_FWZ		20	//Strojenie filtra wartości zadanej
#define STRP_KATA_POCH_FWE		21	//Strojenie filtra wartości wejściowej
#define STRP_PRED_POCH_KP		22	//strojenie wzmocnienia w regulatorze prędkości kątowej pochylenia
#define STRP_PRED_POCH_KI		23	//strojenie członu całkujacego w regulatorze prędkości kątowej pochylenia
#define STRP_PRED_POCH_KD		24	//strojenie członu różniczkującego w regulatorze prędkości kątowej pochylenia
#define STRP_PRED_POCH_KW		25	//strojenie wzmocnienia akcji wyprzedzającej
#define STRP_PRED_POCH_FD		26	//Strojenie filtra sygnału różniczkowanego
#define STRP_PRED_POCH_FWZ		27	//Strojenie filtra wartości zadanej
#define STRP_PRED_POCH_FWE		28	//Strojenie filtra wartości wejściowej

#define STRP_KATA_ODCH_KP		29	//strojenie wzmocnienia w regulatorze odchylenia
#define STRP_KATA_ODCH_KI		30	//strojenie członu całkujacego w regulatorze odchylenia
#define STRP_KATA_ODCH_KD		31	//strojenie członu różniczkującego w regulatorze odchylenia
#define STRP_KATA_ODCH_KW		32	//strojenie wzmocnienia akcji wyprzedzającej
#define STRP_KATA_ODCH_FD		33	//Strojenie filtra sygnału różniczkowanego
#define STRP_KATA_ODCH_FWZ		34	//Strojenie filtra wartości zadanej
#define STRP_KATA_ODCH_FWE		35	//Strojenie filtra wartości wejściowej
#define STRP_PRED_ODCH_KP		36	//strojenie wzmocnienia w regulatorze prędkości kątowej odchylenia
#define STRP_PRED_ODCH_KI		37	//strojenie członu całkujacego w regulatorze prędkości kątowej odchylenia
#define STRP_PRED_ODCH_KD		38	//strojenie członu różniczkującego w regulatorze prędkości kątowej odchylenia
#define STRP_PRED_ODCH_KW		39	//strojenie wzmocnienia akcji wyprzedzającej
#define STRP_PRED_ODCH_FD		40	//Strojenie filtra sygnału różniczkowanego
#define STRP_PRED_ODCH_FWZ		41	//Strojenie filtra wartości zadanej
#define STRP_PRED_ODCH_FWE		42	//Strojenie filtra wartości wejściowej

#define STRP_WYSOKOSCI_KP		43	//strojenie wzmocnienia w regulatorze wysokości
#define STRP_WYSOKOSCI_KI		44	//strojenie członu całkujacego w regulatorze wysokości
#define STRP_WYSOKOSCI_KD		45	//strojenie członu różniczkującego w regulatorze wysokości
#define STRP_WYSOKOSCI_KW		46	//strojenie wzmocnienia akcji wyprzedzającej
#define STRP_WYSOKOSCI_FD		47	//Strojenie filtra sygnału różniczkowanego
#define STRP_WYSOKOSCI_FWZ		48	//Strojenie filtra wartości zadanej
#define STRP_WYSOKOSCI_FWE		49	//Strojenie filtra wartości wejściowej
#define STRP_PRED_ZWYS_KP		50	//strojenie wzmocnienia w regulatorze prędkości zmiany wysokości
#define STRP_PRED_ZWYS_KI		51	//strojenie członu całkujacego w regulatorze prędkości zmiany wysokości
#define STRP_PRED_ZWYS_KD		52	//strojenie członu różniczkującego w regulatorze prędkości zmiany wysokości
#define STRP_PRED_ZWYS_KW		53	//strojenie wzmocnienia akcji wyprzedzającej
#define STRP_PRED_ZWYS_FD		54	//Strojenie filtra sygnału różniczkowanego
#define STRP_PRED_ZWYS_FWZ		55	//Strojenie filtra wartości zadanej
#define STRP_PRED_ZWYS_FWE		56	//Strojenie filtra wartości wejściowej

#define STRP_NAWI_POLN_KP		57	//strojenie wzmocnienia w regulatorze nawigacji w kierunku północnym
#define STRP_NAWI_POLN_KI		58	//strojenie członu całkujacego w regulatorze nawigacji w kierunku północnym
#define STRP_NAWI_POLN_KD		59	//strojenie członu różniczkującego w regulatorze nawigacji w kierunku północnym
#define STRP_PRED_POLN_KP		60	//strojenie wzmocnienia w regulatorze prędkości w kierunku północnym
#define STRP_PRED_POLN_KI	 	61	//strojenie członu całkujacego w regulatorze prędkości w kierunku północnym
#define STRP_PRED_POLN_KD		62	//strojenie członu różniczkującego w regulatorze prędkości w kierunku północnym
#define STRP_NAWI_WSCH_KP		63	//strojenie wzmocnienia w regulatorze nawigacji w kierunku wschodnim
#define STRP_NAWI_WSCH_KI		64	//strojenie członu całkujacego w regulatorze nawigacji w kierunku wschodnim
#define STRP_NAWI_WSCH_KD		65	//strojenie członu różniczkującego w regulatorze nawigacji w kierunku wschodnim
#define STRP_PRED_WSCH_KP		66	//strojenie wzmocnienia w regulatorze prędkości w kierunku wschodnim
#define STRP_PRED_WSCH_KI		67	//strojenie członu całkujacego w regulatorze prędkości w kierunku wschodnim
#define STRP_PRED_WSCH_KD		68	//strojenie członu różniczkującego w regulatorze prędkości w kierunku wschodnim
#define LICZBA_STROJONYCH_PARAMETROW_PID	69

//definicje temperatur kalibracji żyroskopów
#define TEMP_KAL_ZIMNO		(10.f + KELVIN)
#define TEMP_KAL_POKOJ		(25.f + KELVIN)
#define TEMP_KAL_GORAC		(40.f + KELVIN)
#define TEMP_KAL_ODCHYLKA	5.f
#define OBR_KAL_WZM			3	//liczba obrótów podczas kalibracji wzmocnienia żyroskopów

//indeksy pola temperatura w uni wymiany CM4
//temepratury:	0=MS5611, 1=BMP851, 2=ICM42688, 3=LSM6DSV, 4=ND130, 5=MS4525
#define TEMP_BARO1	0
#define TEMP_BARO2	1
#define TEMP_IMU1	2
#define TEMP_IMU2	3
#define TEMP_CISR1	4	//temperatura wewnętrznego czujnika ciśnienia różnicowego np. ND130
#define TEMP_CISR2	5	//temperatura zewnetrznego czujnika ciśnienia różnicowego np. MS4525
#define TEMP_BARO3	6

#define CZAS_KALIBRACJI		1000	//obiegów pętli głównej po 5ms

//definicje sekwencera kalibracji wzmocnienia żyroskopów
#define SEKW_KAL_WZM_ZYRO_R		0
#define SEKW_KAL_WZM_ZYRO_Q		1
#define SEKW_KAL_WZM_ZYRO_P		2
//#define SEKW_KAL_SKAL_CISN		3


//identyfikatory kalibrowanych magnetometrów
#define MAG1			0x10
#define MAG2			0x20
#define MAG3			0x30
#define KALIBRUJ		0x08		//sygnalizuje trwanie kalibracji w przeciwieństwie do etapu sprawdzenia
#define ZERUJ			0x04		//sygnalizuje potrzebę wyzerowania ekstremów wskazań magnetometru przed pomiarem
#define MASKA_OSI		0x03
#define MASKA_CZUJNIKA	0xF0
//#define NORM_AMPL_MAG	1000		//znormalizowana długość wektora magnetometru
#define LICZBA_MAGNETOMETROW	3

#define LICZBA_POMIAROW_MAG_DOPASOWANIA_DO_SFERY	2000		//trzeba zebrać tyle pomiarów aby dopasować obracany magnetometr do sfery
#define WYSOKOSC10PIETER	28.0f	//wysokość w metrach 10 pięter


//definicje trybów regulacji
#define REG_WYLACZ		0		//regultor wyłączony
#define REG_RECZNA		1		//regulacja ręczna, bezpośrednio z drążków aparatury
#define REG_AKRO		2		//regulacja akrobacyjna, steruje pochodną parametru głównego: prędkością kątową lub prędkości zmiany wysokości
#define REG_STAB		3		//regulacja stabilizująca, steruje parametrem głównym: kątem lub wysokością
#define REG_AUTO		4		//regulacja automatyczna, steruje wartością nadrzędną czyli nawigacją po wspołrzędnych geograficznych


//definicje głwnych regulowanych parametrów (oprócz tego każdy ma regulator pochodnej parametru głównego)
#define PRZE	0    //regulator sterowania przechyleniem (lotkami w samolocie)
#define POCH	1    //regulator sterowania pochyleniem (sterem wysokości)
#define ODCH    2    //regulator sterowania odchyleniem (sterem kierunku)
#define WYSO	3    //regulator sterowania wysokością
#define POZN	4    //regulator sterowania położeniem północnym
#define POZE	5    //regulator sterowania położeniem wschodnim

#define LICZBA_REG_PARAM  6 //liczba regulowanych parametrów



//definicje Bitów Trybu Lotu składających się na Tryb Lotu, określających zakres włączonej funkcjonalności
#define BTR_UZBROJONY		0x80	//bit uzbrojenia silników
#define BTR_NAWIG_AUTO		0x40	//bit autonomicznej nawigacji
#define BTR_STAB_KATOW		0x20	//bit stabilizacji PID kątów
#define BTR_TRWA_LOT		0x10	//bit trwania lotu, czyli kopter wytwarza ciąg potrzebny do zawisu

//definicje Trybów Lotu.
#define TL_BEZP				0x00	//regulatory i nawigacja wyłączone, silniki zatrzymane
#define TL_RECZ				BTR_UZBROJONY	//silniki sterowane ręcznie w celach diagnostycznych
#define TL_AKRO				BTR_UZBROJONY + 1 	//lot akrobacyjny PID steruje tylko prędkościami kątowymi
#define TL_STAB				BTR_UZBROJONY + BTR_STAB_KATOW 		//lot ze stabilizacją kątów
#define TL_LAD_STAB			TL_STAB + 1
#define TL_AUTO				TL_STAB + BTR_NAWIG_AUTO	//lot autonomiczny z nawigają po punktach
#define TL_LAD_AUTO			TL_AUTO + 1		//lądowanie w trybie autonomicznym
#define TL_WZN_AUTO			TL_AUTO	+ 2		//kopter wznosi się na nominalnej prędkości pionowej

//analiza rezonansu drgań konstrukcji na bazie FFT
#define FFT_WYKLADNIK_MIN		6		//najmniejszy wykładnik FFT 2^6 = 64
#define FFT_WYKLADNIK_MAX		12		//największy wykładnik FFT 2^12 = 4096
#define FFT_MAX_ROZMIAR			4096	//największy rozmiar danych do liczenia FFT
#define LICZBA_TESTOW_FFT		100		//liczba warunków pracy dla których zdeto komplet FFT np, różnych wysterowań silników
#define LICZBA_ZMIENNYCH_FFT	6	//z tylu zmiennych są liczone FFT
#define LICZB_FLOAT_WRAMCE		96
#define LICZNIK_PREDKOSCI_HAMOWANIA	2	//co tyle obiegów pętli głównej zmniesz wysterowanie rozpędzonego silnika po teście

//definicje wielkości filtrów
#define MAX_FILTR_CZLONU_D		255		//maksymalna wartość podstawy filtra czonu różniczkującego PID
#define MAX_FILTR_WART_ZAD		255		//maksymalna wartość podstawy filtra wartości zadanej
#define MAX_FILTR_WART_WEJ		31		//maksymalna wartość podstawy filtra wartości wejsciowej
//#define MAX_PROC_WYPRZEDZENIA	100		//maksymalna wartość procentowej wartosci wyprzedzenia regulatora PID

#define ROZMIAR_BUFORA_BLEDOW	8		//bufor do przechowywania ostatnich błędów przekazywanych z CM4 do CM7
#define MASKA_LICZNIKA_BLEDOW	0x07
#define LICZBA_BRAKOW_DOSTEPU_DO_SEMAFORA_JAKO_BLAD	3	//tyle razy z rzędu nie udało się dostać semafora mechanizmu wymiany danych między rdzeniami

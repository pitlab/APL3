/*
 * wymiana.h
 *
 *  Created on: Dec 5, 2024
 *      Author: PitLab
 */

#ifndef INC_WYMIANA_H_
#define INC_WYMIANA_H_
#include "stm32h7xx_hal.h"
#include "semafory.h"
#include "KanalyPID.h"
#include "SysDefWspolny.h"


#define ROWNAJ_DO32B(adres)				((adres + 3) & 0xFFFFFFFC)

#define ROZMIAR_BUF8_WYMIANY_CM4		ROWNAJ_DO32B(sizeof(stWymianyCM4_t))
#define ROZMIAR_BUF8_WYMIANY_CM7		ROWNAJ_DO32B(sizeof(stWymianyCM7_t))
#define ROZMIAR_BUF32_WYMIANY_CM4		ROZMIAR_BUF8_WYMIANY_CM4 / 4
#define ROZMIAR_BUF32_WYMIANY_CM7		ROZMIAR_BUF8_WYMIANY_CM7 / 4
#define ROZMIAR_ROZNE_FLOAT				12
#define ROZMIAR_ROZNE_SHORT				24
#define ROZMIAR_ROZNE_CHAR				48

//definicje poleceń przekazywanych z CM4 do CM7
#define POL4_NIC					0	//nic nie rób
#define POL4_WLACZ_OD1				1	//włącz wyjście otwarty dren 1
#define POL4_WLACZ_OD2				2	//włącz wyjście otwarty dren 2
#define POL4_WYLACZ_OD1				3	//wyłącz wyjście otwarty dren 1
#define POL4_WYLACZ_OD2				4	//wyłącz wyjście otwarty dren 2
#define POL4_MOW_UZBROJONE			5	//rozpocznil wymowę komunikatu silniki uzbrojone
#define POL4_MOW_ROZBROJONE			6	//rozpocznil wymowę komunikatu silniki rozbrojone
#define POL4_MOW_WYSOKOSC			7
#define POL4_MOW_NAPIECIE			8
#define POL4_MOW_TEMPERAT			9
#define POL4_MOW_PREDKOSC			10
#define POL4_MOW_KIERUNEK			11
#define POL4_CZYTAJ_KALIBR_TEMP		12	//odczytaj kalibrację czujnik temperatury CPU


//definicje poleceń przekazywanych z CM7 do CM4
#define POL7_NIC					0	//nic nie rób
#define POL7_KALIBRUJ_ZYRO_ZIM		1	//uruchom kalibrację zera żyroskopów na zimno 10°C
#define POL7_KALIBRUJ_ZYRO_POK		2	//uruchom kalibrację zera żyroskopów w temperaturze pokojowej 25°C
#define POL7_KALIBRUJ_ZYRO_GOR		3	//uruchom kalibrację zera żyroskopów na gorąco 40°C
#define POL7_ZERUJ_CALKE_ZYRO		4	//zeruje całkę żyroskopów przed kalibracją
#define POL7_CALKUJ_PRED_KAT		5	//całkuje prędkość kątową z żyroskopów
#define POL7_KALIBRUJ_ZYRO_WZMR		6	//uruchom kalibrację wzmocnienia żyroskopów R
#define POL7_KALIBRUJ_ZYRO_WZMQ		7	//uruchom kalibrację wzmocnienia żyroskopów Q
#define POL7_KALIBRUJ_ZYRO_WZMP		8	//uruchom kalibrację wzmocnienia żyroskopów P
#define POL7_CZYTAJ_WZM_ZYROP		9	//odczytaj wzmocnienia żyroskopów P
#define POL7_CZYTAJ_WZM_ZYROQ		10	//odczytaj wzmocnienia żyroskopów Q
#define POL7_CZYTAJ_WZM_ZYROR		11	//odczytaj wzmocnienia żyroskopów R

#define POL7_KAL_ZERO_MAGN1			12	//uruchom kalibrację zera magnetometru 1
#define POL7_KAL_ZERO_MAGN2			13	//uruchom kalibrację zera magnetometru 2
#define POL7_KAL_ZERO_MAGN3			14	//uruchom kalibrację zera magnetometru 3
#define POL7_ZAPISZ_KONF_MAGN1		15	//zapisz konfigurację magnetometru 1
#define POL7_ZAPISZ_KONF_MAGN2		16	//zapisz konfigurację magnetometru 2
#define POL7_ZAPISZ_KONF_MAGN3		17	//zapisz konfigurację magnetometru 3
#define POL7_POBIERZ_KONF_MAGN1		18	//pobiera współczynniki kalibracyjne magnetometru 1
#define POL7_POBIERZ_KONF_MAGN2		19	//pobiera współczynniki kalibracyjne magnetometru 2
#define POL7_POBIERZ_KONF_MAGN3		20	//pobiera współczynniki kalibracyjne magnetometru 3
#define POL7_ZERUJ_EKSTREMA			21	//zeruje wartosci zebranych ekstremów magnetometru
#define POL7_INICJUJ_USREDN			22	//inicjuje prametry przed startem
#define POL7_ZERUJ_LICZNIK			23	//zeruje licznik uśredniana przed kolejnym cyklem
#define POL7_USREDNIJ_CISN1			24	//uśredniania ciśnienia 1 czujników ciśnienia bezwzględnego
#define POL7_USREDNIJ_CISN2			25	//uśredniania ciśnienia 2 czujników ciśnienia bezwzględnego
#define POL7_CZYTAJ_FRAM_U8			26	//odczytaj i wyślij zawartość FRAM spod podanego adresu
#define POL7_ZAPISZ_FRAM_U8			27	//zapisz przekazane dane do FRAM pod podany adres
#define POL7_CZYTAJ_FRAM_FLOAT		28	//odczytaj i wyślij zawartość FRAM spod podanego adresu
#define POL7_ZAPISZ_FRAM_FLOAT		29	//zapisz przekazane dane do FRAM pod podany adres
#define POL7_KASUJ_DRYFT_ZYRO		30	//kasuje dryft kątów z żyroskopu sprowadzajac je do wartości z akcelerometru
//
#define POL7_ZAPISZ_KONFIG_PID		32	//zapisuje konfogurację PID do FRAM oraz do zmiennych roboczych
#define POL7_ZBIERAJ_EKSTREMA_RC	33	//rozpoczyna zbieranie ekstremalnych wartości kanałów obu odbiorników RC
#define POL7_ZAPISZ_EKSTREMA_RC		34	//kończy zbieranie ekstremalnych wartości kanałów obu odbiorników RC i zapisuje wyniki do FRAM
#define POL7_ZAPISZ_PWM_NAPEDU		35	//zapsuje nastawy wysterowania napędu dla wartości jałowej, minimalnej, zawisu i maksymalnej
#define POL7_ZAPISZ_TRYB_REG		36	//zapisuje tryb pracy 4 podstawowych regulatorów
#define POL7_RESETUJ_CM4			37	//resetuj rdzeń CM4, zwykle po zmianie konfiguracji
#define POL7_NORMALIZUJ_WEJ_RC		38	//normalizuj wskazane wejście RC
#define POL7_PRZELADUJ_WSKAZN_LED	39	//odczytaj konfigurację wskaźników LED z pamieci FRAM i załaduj do zmiennych aby wprowadzona zmiana stała się widoczna
#define POL7_WYSTERUJ_SILNIKI_AD	40	//Włącz wysteruj silniki podanymi wartościami podczas Analizy Drgań
#define POL7_PRZYWROC_NAPED			41	//przywróć funkcję napędu dla silników po analizie FFT rezonansu ramy
#define POL7_PRZELADUJ_PID			42	//ponownie załaduj konfigurację PID aby odświeżyć usyawienia po zmianie
#define POL7_CZYTAJ_KALIBR_TEMP		43	//przesyła odczytaną kalibrację czujnika temperatury CPU
#define POL7_CZYTAJ_CZAS_PETLI_GL	44	//odczytuje czas wykonania fragmentów petli głównej
#define POL7_REKONFIG_WEJSCIA_RC	45	//wykonuje ponowną konfigurację wejść RC po zmianie konfiguracji we FRAM
#define POL7_REKONFIG_WYJSCIA_RC	46	//wykonuje ponowną konfigurację wyjść RC po zmianie konfiguracji we FRAM
#define POL7_URUCHOM_INDENT_SILN	47	//uruchamia identyfikację silników
#define POL7_INICJUJ_KAL_MNK		48	//unicjuje zmienne do kalibracji metodą MNK
#define POL7_KAL_MAGN_MNK			49	//uruchom kalibrację magnetometrów metodą najmniejszych kwadratów
#define POL7_POBIERZ_KAL_MAGN12		50	//pobiera wartości kalibracji magnetometrów 1 i 2 i wysyła do CM7
#define POL7_KASUJ_KAL_MAGN1		51	//kasuj kalibrację magnetometru 1
#define POL7_KASUJ_KAL_MAGN2		52	//kasuj kalibrację magnetometru 2
#define POL7_KASUJ_KAL_MAGN3		53	//kasuj kalibrację magnetometru 3
#define POL7_INICJUJ_ELIPSOIDA		54	//unicjuje zmienne do kalibracji magnetometru metodą dopasowania do elipsoidy
#define POL7_KAL_MAGN_ELIPSOIDA		55	//uruchom kalibrację magnetometrów metodą dopasowania do elipsoidy
#define POL7_POBIERZ_KAL_MAGN1		56	//pobiera kalibrację magnetometru 1 wykonaną metodą dopasowania do elipsoidy
#define POL7_POBIERZ_KAL_MAGN2		57	//pobiera kalibrację magnetometru 2 wykonaną metodą dopasowania do elipsoidy
#define POL7_POBIERZ_KAL_MAGN3		58	//pobiera kalibrację magnetometru 3 wykonaną metodą dopasowania do elipsoidy
#define POL7_ZERUJ_KATY_ZYRO		59	//zeruje kąty całkowane z prędkosci katowych żyroskopów

#define POL7_CZYSC_BLEDY			99	//polecenie kasuje błąd zwrócony przez poprzednie polecenie


#define ROZMIAR_BUFORA_IMU	8		//rozmiar bufora kołowego przechowującego ostarnie dane z szybkiego IMU
#define MASKA_BUFORA_IMU	0x07	//maska do zawijania bufora kołowego

//definicje bitów zmiennej nFlagiMiedzyrdzeniowe
#define FMR_SA_DANE_CM4		0x0001
#define FMR_SA_DANE_CM7		0x0002
#define FMR_SPRAWDZ_CM4		0x0100
#define FMR_SPRAWDZ_CM7		0x0200

//definicje pól zmiennej sNowyPomiar
#define NP_MAG1			0x0001
#define NP_MAG2			0x0002
#define NP_MAG3			0x0004
#define NP_EXT_IAS		0x0008
#define NP_WYS1			0x0010
#define NP_WYS2			0x0020
#define NP_WYS3			0x0040
#define NP_KAL_MAG1		0x0100	//pomiar magnetometru do celów kalibracji - flaga zdejmowana jest w funkcji kalibracji
#define NP_KAL_MAG2		0x0200
#define NP_KAL_MAG3		0x0400

//definicje kątow
#define PRZE	0
#define POCH	1
#define ODCH	2

typedef struct _GNSS
{
	double dDlugoscGeo;
	double dSzerokoscGeo;
	float fPredkoscWzglZiemi;
	float fKurs;
	float fPredkoscN;
	float fPredkoscE;
	float fWysokoscElips;	//wysokość wzgledem elipsoidy GRS80
	float fHdop;
	float fVdop;
	uint8_t cLiczbaSatelit;
	uint8_t cFix;
	uint8_t cGodz, cMin, cSek;
	uint8_t cDzien, cMies, cRok;
} stGnss_t;

//definicje struktury zawierajacej syntetyczne dane bezzałogowca (niezależne od konkretnych czujników)
typedef struct _BSP
{
	float fPrzyspieszenie[3];		//przyspieszenie ruchu z usunietą grawitacją [m/s^2]
	float fZyro[3];			//prędkość kątowa po FK z usuniętym biasem [rad/s]
	float fMagne[3];		//[uT]
	float fKatIMU[3];
	float fIAS;
	double dDlugoscGeo;
	double dSzerokoscGeo;
	double dXPółn;			//współrzędna X wegług PL-2000 [m]
	double dYWsch;			//współrzędna Y wegług PL-2000 [m]
	float fXPółn;			//współrzędna X wegług PL-2000 [m]
	float fYWsch;			//współrzędna Y wegług PL-2000 [m]
	float fWysokoscMSL;		//[m.n.p.m]
	float fWysokoscAGL;		//[m]
	float fPredkoscN;
	float fPredkoscE;
	float fPredkoscD;
	float fKursGeo;
} stBSP_t;

//definicje struktury danych IMU potrzebnych do szybkich obliczeń typu filtry czy FFT
typedef struct
{
	float fAkcel[ROZMIAR_BUFORA_IMU][3];		//[m/s^2]
	float fZyro[ROZMIAR_BUFORA_IMU][3];			//[rad/s]
	uint8_t cIndeksProbki;						//bieżący wskaźnik pozycji w buforze pomiarów żyro i akcel w zakresie 0..ROZMIAR_BUFORA_IMU
} stSzybkieIMU_t;

typedef union
{
	float f32[ROZMIAR_ROZNE_FLOAT];
	uint32_t U32[ROZMIAR_ROZNE_FLOAT];
	uint16_t U16[ROZMIAR_ROZNE_SHORT];
	uint8_t U8[ROZMIAR_ROZNE_CHAR];
}  uRozne_t;

typedef struct
{
	float fX[10];	//wektor stanu filtra
	float fK[10];	//wybrane elementy wzmocnienia Kalmana
} stKalmanWys_t;

typedef struct
{
	float fX[12];	//wektor stanu filtra
} stKalmanKalibrMag_t;

typedef struct
{
	float fX[10];	//wektor stanu filtra
	float fYa1[3];	//innowacja akcelerometrem 1
	float fYa2[3];	//innowacja akcelerometrem 2
	float fYm1[3];	//innowacja magnetometrem 1
	float fYm2[3];	//innowacja magnetometrem 2
	float fYm3[3];	//innowacja magnetometrem 3
	float fKży[3];	//wzmocnienie K dla biasu żyroskopu 1
	float fKa1[3];	//wzmocnienie K dla biasu akcelerometru 1
	float fKa2[3];	//wzmocnienie K dla biasu akcelerometru 2
	float fKm1[3];	//wzmocnienie K dla biasu magnetometru 1
	float fKm2[3];	//wzmocnienie K dla biasu magnetometru 2
	float fKm3[3];	//wzmocnienie K dla biasu magnetometru 3

} stKalmanKąta_t;

typedef struct
{
	uint16_t sOdległość;	//zmierzona odległość [mm]
	uint8_t cStatusPomiaru;	//0 = poprawny pomiar; 1=estymator sigma poniżej progu, 2=sygnał poniżej progu , 4=faza poza zakresem, 5=błąd sprzętowy, 7=faza nie pasuje, 8=błąd algorytmu, 14=nieważny zakres
	uint8_t cNowyPomiar;	//licznik inkrementowany co pomiar
	float fSigma;			//estymator sigma w [mm]
	float fReflektancjaCelu;
	float fNatężenieTła;
} stTOF_t;

typedef struct
{
	float fOdległość;	//[m]
	float fTempCzujnika;	//temperature czujnika w K
	uint16_t sNatężenieSygnału;	//w zakresie 0..65535
} st_Lidar_t;

typedef struct
{
	float fSinPhi;	//sinus kąta Phi policzony raz aby nie powtarzać obliczeń w kolejnych funkcjach w obu rdzeniach
	float fCosPhi;
	float fSinThe;
	float fCosThe;
	float fSinPsi;
	float fCosPsi;
} stMat_t;

#define ODPOWIEDZ_U8	31	//komórka tablicy U8 odpowiedzialna za przekazywanie odpowiedzi na polecenia kalibracyjne
#define POSTEP_PROCESU_U16	12	//komórka tablicy U16 odpowiedzialna za przekazywanie postępu procesu
#define POSTEP_U16_KALIBRACJI1	20	//komórka tablicy U16 odpowiedzialna za przekazywanie postępu kalibracji magnetometru 1
#define POSTEP_U16_KALIBRACJI2	21	//komórka tablicy U16 odpowiedzialna za przekazywanie postępu kalibracji magnetometru 2
#define POSTEP_U16_KALIBRACJI3	22	//komórka tablicy U16 odpowiedzialna za przekazywanie postępu kalibracji magnetometru 3
//definicja struktury wymiany danych wychodzących z rdzenia CM4
//typedef struct _stWymianyCM4
typedef struct
{
	float fAkcel1[3];		//[m/s^2]
	float fAkcel2[3];		//[m/s^2]
	float fZyroSur1[3];		//[rad/s]
	float fZyroSur2[3];		//żyroskop surowy - potrzebne do kalibracji i wyznaczania charakterystyki dryftu
	float fZyroKal1[3];		//[rad/s]
	float fZyroKal2[3];		//żyroskop skalibrowany
	float fMagne1[3];
	float fMagne2[3];
	float fMagne3[3];
	float fDługośćWektoraMagn[LICZBA_MAGNETOMETROW];	//długość wektora magnetycznego wszystkich 3 magnetometrów
	float fKątIMU1[3];		//[rad]
	float fKątIMU2[3];
	float fKątZyro1[3];		//[rad]
	float fKątZyro2[3];
	float fKątAkcel[3];		//[rad]
	float fKątKwater[3];
	float fCisnieBzw[3];	//Ciśnienie bezwzględne [Pa]
	float fWysokoMSL[3];	//Wysokość nad poziomem morza [m]
	float fWysokoAGL[3];	//Wysokość nad poziomem startu [m]
	float fWariometr[3];	//prędkość pionowa [m/s]
	float fCisnRozn[2];		//0=ND130, 1=MS2545
	float fPredkosc[2];		//[m/s]
	float fTemper[7];		//0=MS5611, 1=BMP851, 2=ICM42688 [K], 3=LSM6DSV [K], 4=ND130, 5=MS2545, 6=BMP585
	float fTemperCPU;		//temperatura rdzeni kontrolera
	float fKwaAkc[4];		//kwaternion wektora przyspieszenia
	float fKwaMag[4];		//kwaternion wektora magnetycznego
	float fNapiecieWej[2];	//napięcie wejsciowe na gnieździe zasilajacym autopilota
	float fNapiecieUSB;		//napięcie na szynie zasilania USB
	float fNapiecieSerw;	//napięcie na magistrali serw
	float fNapiecieBatRTC;	//napięcie baterii RTC
	float fNapiecieAku[2];	//napięcie obu pakietów z czujników prądu i napiecia
	float fPradAku[2];		//prąd pobierany z obu pakietów odczytany z czujników prądu i napiecia
	float fEnergiaPobr[2];	//energia pobrana z obu baterii
	float fNapCzujZewn[4];	//napięcie czujników zewnętrznych podłączanych do gniazd APL3
	float fStrojenie[LICZBA_KAN_RC_DO_STROJENIA_PID];	//wartość bieżacych parametrów używanych do strojenia PID
	uRozne_t uRozne;		//unia różnych typów danych ogólnego zastosowania
	uint8_t cRozmiar;		//rozmiar danych przekazywanych w polu fRozne
	uint16_t sAdres;		//adres danych przekazywanych w polu fRozne
	stGnss_t stGnss[2];		//struktura danych z odbiorników GNSS
	stPID_t stPID[LICZBA_PID];	//tablica struktur danych regulatorów PID
	int16_t sSilnik[KANALY_MIKSERA];	//wartości wysterowania silników wychodzące z miksera
	int16_t sWyjscieRC[KANALY_WYJSC_RC];	//finalne wartość wysterowania serw lub silników po uwzględnieniu konfiguracji wyjść
	int16_t sKanalRC[KANALY_ODB_RC];
	float fFiltrowaneKanalyRC[LICZBA_REG_PARAM];	//przefiltrowana wartość 4 podstawowych kanałów sterujących RC - uwaga, zmienna jest indeksowana po LICZBA_REG_PARAM
	uint8_t cPolecenieDShot;
	uint8_t cJakoscUpLinkuRC1;	//procentowo przedstawiona jakość łącza do aktywnego odbiornika
	uint8_t cJakoscUpLinkuRC2;	//procentowo przedstawiona jakość łącza do aktywnego odbiornika
	uint8_t cJakoscDnLinkuRC;	//procentowo przedstawiona jakość łącza z aktywnego odbiornika (telemetrii)
	uint8_t cTrybLotu;		//tryb lotu jako zestaw bitów określających funkcjonalności realizowane w danym czasie
	uint16_t sNowyPomiar;	//zestaw flag informujacych o pojawieniu się nowego pomiaru z wolno aktualizowanych czujników po I2C
	uint8_t cBuforBłędów[ROZMIAR_BUFORA_BLEDOW];	//bufor do przechowywania ostatnich błędów przekazywanych z CM4 do CM7
	uint32_t nZainicjowano;		//zestaw flag inicjalizacji sprzętu
	uint32_t nBrakCzujnika;		//zestaw flag obecnosci czujników   ZROBIC: przenieść do Różne
	uint8_t cWykonajPolecenie;	//numer polecenia do wykonania przez CM7
	uint8_t cPotwierdzenieWykonania;	//potwierdza wykonanie polecenia przysłanego przez CM7
	uint32_t ndT;
	stBSP_t stBSP;				//struktura zawierajaca syntetyczne dane bezzałogowca (niezależne od konkretnych czujników)
	stSzybkieIMU_t stSzybkieIMU;//struktura zawierajaca bufor kołowy i indeks szybkich danych z IMU aby na styku procesorów nie dochodziło do gubienia i powtarzania danych
	stKalmanWys_t stKalmanWys;	//struktura z danymi do debugowania filtra Kalmana wysokości
	stKalmanKąta_t stKalmanKąta;//struktura z danymi do debugowania rozszeroznego filtra Kalmana estymacji katów orientacji
	stTOF_t stTOF;				//struktura danych pomiarowych czujnika odległości VL53LC1
	st_Lidar_t st_Lidar;		//struktura danych pomiarowych lidaru Benewake
//	stMat_t stMat;				//zestaw obliczeń funkcji trygonometrycznych kątów Eulera policzony raz aby nie powtarzać obliczeń w kolejnych funkcjach w obu rdzeniach
	stKalmanKalibrMag_t stKalmanKalibrMag;	//struktura z danymi do debugowania filtra Kalmana kalibracji magnetometrów
} stWymianyCM4_t;


#define SYM_WLACZONA	0x01	//flaga włączenia symulacji
#define SYM_OBRACAJ_X	0x02
#define SYM_OBRACAJ_Y	0x04
#define SYM_OBRACAJ_Z	0x08

//definicja struktury symulatora kątów
typedef struct
{
	uint8_t cFlagi;				//flagi bitowe informujące o włączeniu symulacji
	float fAkcelerometr[3];		//składowe symulowanego wektora przyspieszenia
	float fMagnetometr[3];		//składowe symulowanego wektora magnetycznego
	float fPrędkośćKątowa[3];	//składowe prędkości kątowej obracajacej wektory
	float fCałkaKataObrotu[3];	//całka prędkości kątowej dająca bieżącą wartość kątów
	float fOffsetKąta[3];		//stała wartość dodawana do kąta
} stSym_t;


//definicja struktury wymiany danych wychodzących z rdzenia CM7
typedef struct
{
	uint8_t cWyborOdbiornikaRC;		//wybór źródła danych odbiornika RC dla stWymianyCM4.sKanalRC[]: RC1, RC2, oba zdywersyfikowane
	uint8_t cWykonajPolecenie;		//numer polecenia do wykonania przez CM4
	uint8_t cPotwierdzenieWykonania;	//potwierdza wykonanie polecenia przysłanego przez CM4
	uRozne_t uRozne;				//unia różnych typów danych ogólnego zastosowania
	uint8_t cRozmiar;				//rozmiar danych przekazywanych w polu fRozne
	uint16_t sAdres;				//adres danych przekazywanych w polu fRozne
	stSym_t stSym;					//struktura danych symulatora kątów orientacji
} stWymianyCM7_t;

//unie do konwersji struktur na słowa 32-bitowe
typedef union
{
	stWymianyCM4_t dane;
	uint32_t nSlowa[ROZMIAR_BUF32_WYMIANY_CM4];
} unia_wymianyCM4_t;

typedef union
{
	stWymianyCM7_t dane;
	uint32_t nSlowa[ROZMIAR_BUF32_WYMIANY_CM7];
} unia_wymianyCM7_t;


#endif /* INC_WYMIANA_H_ */

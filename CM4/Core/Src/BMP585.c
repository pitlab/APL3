//////////////////////////////////////////////////////////////////////////////
//
// AutoPitLot v3.0
// Obsługa czujnika ciśnienia BMP585 na magistrali SPI
// Z góry zakładam czas konwersji z uśrednianiem 4 pomiarów ciśnienia wynoszący maksymalnie 2,9 + 5% = 3,045 ms.
// Jeżeli polecenie wykonania pomiaru uruchamiane jest szybciej niż mogla zakonczyć sie
// konwersja, to takie polecenie wychodzi z kodem błędu BLAD_ZA_KROTKI_CZAS
//
// (c) Pit Lab 2026
// http://www.pitlab.pl
//////////////////////////////////////////////////////////////////////////////
#include "BMP585.h"
#include "WymianaCM4.h"
#include "PetlaGlowna.h"
#include "spi.h"
#include "main.h"
#include "Modul_I2P.h"
#include "Czas.h"

// Dopuszczalna prędkość magistrali 1..12MHz
extern SPI_HandleTypeDef hspi2;
extern volatile unia_wymianyCM4_t uDaneCM4;
static uint8_t chBufBMP585[4];
static uint16_t sLicznikUśrednianiaP0 = 0;			//licznik uśredniania ciśnienia zerowego do obliczeń wysokości
static float fWysokośćUśredniona;		//średnia z ostatnich pomiarów wysokości potrzebna do liczenia wariometru
static uint32_t nCzasOstatniejKonwersjiBMP585;
static float fP0_BMP585 = 0.0f;	//ciśnienie P0 do obliczeń wysokości [Pa]



////////////////////////////////////////////////////////////////////////////////
// Wykonaj inicjalizację czujnika. Odczytaj wszystkie parametry konfiguracyjne z EEPROMu
// Parametry: nic
// Zwraca: kod błędu
// Czas wykonania:
////////////////////////////////////////////////////////////////////////////////
uint8_t InicjujBMP585(void)
{
	uint8_t cDane;

	HAL_Delay(2);		//Power-up time 2ms - czas jaki musi upłynąć od pojawienia się VCC do pierwszej komunikacji
	cDane = CzytajSPIu8(BMP5_REG_CHIP_ID);	//sprawdź obecność układu
	if (cDane != 0x51)
		return BLAD_BRAK_CZUJNIKA;

	cDane = CzytajSPIu8(BMP5_REG_CHIP_STATUS);	//sprawdź status konfiguracji magistrali. Musi być ustawiona na SPI
	if (cDane != 0x03)							//SPI MODE0 lub MODE3
		return BLAD_BRAK_CZUJNIKA;

	//ustaw standby bo w takim trybie powinna być robiona konfiguracja
	chBufBMP585[0] = BMP5_REG_ODR_CONFIG;
	chBufBMP585[1] = (0 << 0)|	//pwr_mode: 0=standby
					 (1 << 7);	//deep_dis - disable deep standby
	ZapiszSPIu8(chBufBMP585, 2);

	chBufBMP585[0] = BMP5_REG_OSR_CONFIG;
	chBufBMP585[1] = (2 << 0)|	//osr_t oversampling rate: 0=1x, 1=2x, 2=4x, 3=8x, 4=16x, 5=32x, 6=64x, 7=128x
					 (1 << 3)|	//osr_p overdampling dla ciśnienia - tak samo jak dla temperatury
					 (1 << 6);	//press_en
	ZapiszSPIu8(chBufBMP585, 2);

	chBufBMP585[0] = BMP5_REG_DSP_CONFIG;
	chBufBMP585[1] = (3 << 0)|	//reserved 01
			 	 	 (1 << 2)|	//IIR flush in FORCED mode
					 (0 << 3)|	//Temperature Data Registers IIR selection temeprature data: 0=before IIR filter; 1=after IIR filter
					 (0 << 4)|	//FIFO IIR selection temperature data: 0=before IIR filter; 1=after IIR filter
					 (0 << 5)|	//Shadow Registers IIR selection pressure data: 0=before IIR filter; 1=after IIR filter
					 (0 << 6)|	//FIFO IIR selection pressure data: 0=before IIR filter; 1=after IIR filter
					 (0 << 7);	//Out Of Range IIR selection: 0=before IIR filter; 1=after IIR filter
	ZapiszSPIu8(chBufBMP585, 2);

	//ustaw finalny tryb pracy
	chBufBMP585[0] = BMP5_REG_ODR_CONFIG;
	chBufBMP585[1] = (1 << 0)|	//pwr_mode: 0=standby, 1=normal mode in configured ODR grid, 2=forced one time mode measurement, 3=non stop mode, measurement without further duty cycling
					 (0 << 2)|	//ODR: 0=240Hz, 1=218,5Hz, 2=199,11Hz, 3=179,2Hz, 4=160Hz,, A=100,3Hz
					 (1 << 7);	//deep_dis - disable deep standby
	ZapiszSPIu8(chBufBMP585, 2);

	//ustaw źródło przerwania
	chBufBMP585[0] = BMP5_REG_INT_SOURCE;
	chBufBMP585[1] = (1 << 0)|	//data ready
					 (0 << 1)|	//fifo full
					 (0 << 2)|	//fifo threshold
					 (0 << 3);	//pressure data out of range
	ZapiszSPIu8(chBufBMP585, 2);

	HAL_Delay(4);		//Re-configuration time 4ms

	sLicznikUśrednianiaP0 = LICZBA_PROBEK_USREDNIANIA;	//rozpocznij filtrowanie P0
	return BLAD_OK;
}



////////////////////////////////////////////////////////////////////////////////
// Realizuje sekwencję obsługową czujnika do wywołania w wyższej warstwie
// Parametry: nic
// Zwraca: kod błędu
// Czas wykonania:
////////////////////////////////////////////////////////////////////////////////
uint8_t ObslugaBMP585(void)
{
	uint8_t cBłąd = BLAD_OK;
	int32_t nWartosc[2];
	uint32_t nCzas, nDeltaCzasu;

	if (uDaneCM4.dane.nBrakCzujnika & INIT_BMP585)
		return BLAD_BRAK_CZUJNIKA;

	//Ponieważ zegar SPI = 40MHz a układy mogą pracować z prędkością max 10MHz, przy każdym dostępie przestaw dzielnik zegara na 4
	hspi2.Instance->CFG1 &= ~SPI_BAUDRATEPRESCALER_256;		//maska preskalera
	hspi2.Instance->CFG1 |= SPI_BAUDRATEPRESCALER_4;

	if ((uDaneCM4.dane.nZainicjowano & INIT_BMP585) != INIT_BMP585)	//jeżeli czujnik nie jest zainicjowany
	{
		sLicznikUśrednianiaP0++;	//na tym etapie zmienna zlicza próby inicjalizacji
		if (sLicznikUśrednianiaP0 > MAX_PROB_INICJALIZACJI)
			uDaneCM4.dane.nBrakCzujnika |= INIT_BMP585;

		cBłąd = InicjujBMP585();
		if (cBłąd)
			return cBłąd;
		uDaneCM4.dane.nZainicjowano |= INIT_BMP585;
		nCzasOstatniejKonwersjiBMP585 = PobierzCzasT7();
	}
	else
	{
		chBufBMP585[0] = CzytajSPIu8(BMP5_REG_INT_STATUS);	//sprawdź status pomiaru
		if ((chBufBMP585[0] & 0x01) == 0x00)		//Data Ready
			return BLAD_ZA_KROTKI_CZAS;

		//konwersja się zakonczyła, odczytaj pomiar
		nCzas = PobierzCzasT7();
		nDeltaCzasu = MinalCzas2T7(nCzasOstatniejKonwersjiBMP585, nCzas);
		nCzasOstatniejKonwersjiBMP585 = nCzas;

		CzytajBuforSPIsmp(BMP5_REG_TEMP_DATA_XLSB, nWartosc, 2);	//odczyt rejestrów temperatury i ciśnienia

		uDaneCM4.dane.fTemper[TEMP_BARO3] = (7 * uDaneCM4.dane.fTemper[TEMP_BARO3] + ((float)nWartosc[0] / 65536.0f) + KELVIN) / 8;
		uDaneCM4.dane.fCisnieBzw[2] = ((float)nWartosc[1] / 64.0f);

		uDaneCM4.dane.fWysokoMSL[2] = WysokoscBarometryczna(uDaneCM4.dane.fCisnieBzw[2], CISNIENIE_QNE, uDaneCM4.dane.fTemper[TEMP_BARO3]);	//wartość bwzezględna, nie wymaga uśredniania
		uDaneCM4.dane.sNowyPomiar |= NP_WYS3;
		fWysokośćUśredniona = ((PODSTAWA_FILTRA_IIR_WARIOMETRU_BMP585 - 1) * fWysokośćUśredniona + uDaneCM4.dane.fWysokoMSL[2]) / PODSTAWA_FILTRA_IIR_WARIOMETRU_BMP585;

		//przygotuj P0
		if (sLicznikUśrednianiaP0)	//czy przygotowanie ciśnienia P0 jeszcze trwa
		{
			fP0_BMP585 = ((PODSTAWA_FILTRA_IIR_P0 - 1) * fP0_BMP585 + uDaneCM4.dane.fCisnieBzw[2]) / PODSTAWA_FILTRA_IIR_P0;
			sLicznikUśrednianiaP0--;
			if (sLicznikUśrednianiaP0 == 0)
			{
				uDaneCM4.dane.nZainicjowano |= INIT_P0_BMP855;
			}
		}
		else
		{
			uDaneCM4.dane.fWysokoAGL[2] = WysokoscBarometryczna(uDaneCM4.dane.fCisnieBzw[2], fP0_BMP585, uDaneCM4.dane.fTemper[TEMP_BARO3]);	//P0 gotowe więc oblicz wysokość
			if ((nDeltaCzasu > 0) && (nDeltaCzasu < 10000))	//nie licz dla zera i długich przestoi, bo to generuje dużą szpilkę danych
				uDaneCM4.dane.fWariometr[2] = (uDaneCM4.dane.fWysokoMSL[2] - fWysokośćUśredniona) * 1000 * KOREKTA_SKALI_FILTRA_WARIOMETRU_BMP585 / nDeltaCzasu;	//dH [m] * 1e3 / t [1e-6 s]
		}

		chBufBMP585[0] = CzytajSPIu8(BMP5_REG_OSR_EFF);
		/*chBufBMP585[1] = CzytajSPIu8(0x20);
		chBufBMP585[2] = CzytajSPIu8(0x21);
		chBufBMP585[3] = CzytajSPIu8(0x22);*/
	}
	return cBłąd;
}

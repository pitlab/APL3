//////////////////////////////////////////////////////////////////////////////
//
// AutoPitLot v3.0
// Obsługa modułu I2P (IiP - Inercyjny i Pneumatyczny)
//
// (c) Pit Lab 2025
// http://www.pitlab.pl
//////////////////////////////////////////////////////////////////////////////
#include <Fram.h>
#include <Main.h>
#include "Modul_I2P.h"
#include "ModulyWew.h"
#include "BMP581.h"
#include "MS5611.h"
#include "ICM42688.h"
#include "LSM6DSV.h"
#include "ND130.h"
#include "WymianaCM4.h"
#include "Czas.h"
#include <KalibracjaMagMetodaElipsoidy.h>

extern SPI_HandleTypeDef hspi2;
extern uint8_t chStanIOwy, chStanIOwe;	//stan wejść IO modułów wewnetrznych
uint16_t sLicznikCzasuKalibracji;
extern volatile unia_wymianyCM4_t uDaneCM4;
float fMnożnikŻyro1[3], fMnożnikŻyro2[3];
float fMnożnikCiśn[LICZBA_CZUJ_CISN];	//mnożnik odpowiedzi czujników ciśnienia
float fPrzesunięcieAkcel1[3];		//przesunięcie zera akcelerometru 1
float fPrzesunięcieAkcel2[3];		//przesunięcie zera akcelerometru 2
double dSuma1[LICZBA_CZUJ_CISN + 1], dSuma2[LICZBA_CZUJ_CISN + 1];	//do uśredniania pomiarów podczas kalibracji czujników
float fSumaCisn[LICZBA_CZUJ_CISN];	//do kalibracji czujników ciśnienia
WspRownProstej3_t stWspKalTempZyro1;		//współczynniki równania prostych do estymacji przesuniecia zera żyroskopu
WspRownProstej3_t stWspKalTempZyro2;		//współczynniki równania prostych do estymacji przesuniecia zera żyroskopu
WspRownProstej1_t stWspKalTempCzujnRozn1;
WspRownProstej1_t stWspKalTempCzujnRozn2;
float fKatMagnetometru1, fKatMagnetometru2, fKatMagnetometru3;	//kąt odchylenia z magnetometru
stMagn_t stMagn;
float fWzmocRegTermostatu = WZMOCNIENIE_REGULATORA_TERMOSTATU;
static uint8_t cLicznikOkresuPWMTermostatu;
static uint8_t cWypelnieniePWM;
float fTemeraturaTermostatu;
uint8_t cTestFram[16];	//zawartość pierwszych 16 bajtów FRAM
extern stKorekcjaMag_t stKorekcjaMag1, stKorekcjaMag2, stKorekcjaMag3;


////////////////////////////////////////////////////////////////////////////////
// wykonuje czynności pomiarowe dla ukłądów znajdujących się na module
// Parametry: nic
// Zwraca: kod błędu
// Czas wykonania:
////////////////////////////////////////////////////////////////////////////////
uint8_t InicjujModulI2P(void)
{
	uint8_t cBłąd = BLAD_OK;
	uint8_t chLiczbaPowtorzen = 3;
	float fTemp1[3], fTemp2[3];	//temperatury na zimno, pokojowo i gorąco dla obu żyroskopów i czujników ciśnienia
	float fOffsetZyro1Z, fOffsetZyro2Z;		//offsety na zimno
	float fOffsetZyro1P, fOffsetZyro2P;		//offsety w temp pokojowej
	float fOffsetZyro1G, fOffsetZyro2G;		//offsety na gorąco
	float fOffsetCisnRoz1Z, fOffsetCisnRoz1P, fOffsetCisnRoz1G;	//offsety czujnika ciśnienia różnicowego 1
	float fOffsetCisnRoz2Z, fOffsetCisnRoz2P, fOffsetCisnRoz2G;	//offsety czujnika ciśnienia różnicowego 2

	//weryfikacja stanu pierwszych 16 bajtów FRAM
	//ZapiszBuforFRAM(FA_USER_VAR, cTestFram, 16);
	CzytajBuforFRAM(FA_USER_VAR, cTestFram, 16);

	do
	{
		//odczytaj tempertury kalibracji: 0=zimna, 1=pokojowa, 2=gorąca
		for (uint16_t n=0; n<3; n++)
		{
			fTemp1[n] = CzytajFramFloat(FAH_ZYRO1_TEMP_ZIM+(4*n));	//temepratury żyroskopu 1 [K]
			fTemp2[n] = CzytajFramFloat(FAH_ZYRO2_TEMP_ZIM+(4*n));	//temepratury żyroskopu 2 [K]
		}
		stWspKalTempZyro1.fTempPok = fTemp1[POK];
		stWspKalTempZyro2.fTempPok = fTemp2[POK];
		stWspKalTempCzujnRozn1.fTempPok = fTemp1[POK];

		//odczytaj kalibrację żyroskopów i licz charakterystykę
		for (uint16_t n=0; n<3; n++)
		{
			cBłąd |= CzytajFramFloatZWalidacja(FAH_ZYRO1_X_PRZ_ZIM+(4*n), &fOffsetZyro1Z, VMIN_PRZES_ZYRO, VMAX_PRZES_ZYRO, VDOM_PRZES_ZYRO);		//offset żyroskopu1 na zimno
			cBłąd |= CzytajFramFloatZWalidacja(FAH_ZYRO2_X_PRZ_ZIM+(4*n), &fOffsetZyro2Z, VMIN_PRZES_ZYRO, VMAX_PRZES_ZYRO, VDOM_PRZES_ZYRO);		//offset żyroskopu2 na zimno

			cBłąd |= CzytajFramFloatZWalidacja(FAH_ZYRO1_X_PRZ_POK+(4*n), &fOffsetZyro1P, VMIN_PRZES_ZYRO, VMAX_PRZES_ZYRO, VDOM_PRZES_ZYRO);		//offset żyroskopu1 w temp pokojowej
			cBłąd |= CzytajFramFloatZWalidacja(FAH_ZYRO2_X_PRZ_POK+(4*n), &fOffsetZyro2P, VMIN_PRZES_ZYRO, VMAX_PRZES_ZYRO, VDOM_PRZES_ZYRO);		//offset żyroskopu2 w temp pokojowej

			cBłąd |= CzytajFramFloatZWalidacja(FAH_ZYRO1_X_PRZ_GOR+(4*n), &fOffsetZyro1G, VMIN_PRZES_ZYRO, VMAX_PRZES_ZYRO, VDOM_PRZES_ZYRO);		//offset żyroskopu1 na gorąco
			cBłąd |= CzytajFramFloatZWalidacja(FAH_ZYRO2_X_PRZ_GOR+(4*n), &fOffsetZyro2G, VMIN_PRZES_ZYRO, VMAX_PRZES_ZYRO, VDOM_PRZES_ZYRO);		//offset żyroskopu2 na gorąco

			cBłąd |= ObliczRownanieFunkcjiTemperatury(fOffsetZyro1Z, fOffsetZyro1P, fTemp1[ZIM], fTemp1[POK], &stWspKalTempZyro1.fAzim[n], &stWspKalTempZyro1.fBzim[n]);	//Żyro 1 na zimno
			cBłąd |= ObliczRownanieFunkcjiTemperatury(fOffsetZyro1P, fOffsetZyro1G, fTemp1[POK], fTemp1[GOR], &stWspKalTempZyro1.fAgor[n], &stWspKalTempZyro1.fBgor[n]);	//Żyro 1 na gorąco
			cBłąd |= ObliczRownanieFunkcjiTemperatury(fOffsetZyro2Z, fOffsetZyro2P, fTemp2[ZIM], fTemp2[POK], &stWspKalTempZyro2.fAzim[n], &stWspKalTempZyro2.fBzim[n]);	//Żyro 2 na zimno
			cBłąd |= ObliczRownanieFunkcjiTemperatury(fOffsetZyro2P, fOffsetZyro2G, fTemp2[POK], fTemp2[GOR], &stWspKalTempZyro2.fAgor[n], &stWspKalTempZyro2.fBgor[n]);	//Żyro 2 na gorąco

			cBłąd |= CzytajFramFloatZWalidacja(FAH_ZYRO1P_WZMOC+(4*n), &fMnożnikŻyro1[n], VMIN_MNOZNIK_ZYRO, VMAX_MNOZNIK_ZYRO, VDOM_MNOZNIK_ZYRO);	//wzmocnienie osi żyroskopu 1
			cBłąd |= CzytajFramFloatZWalidacja(FAH_ZYRO2P_WZMOC+(4*n), &fMnożnikŻyro2[n], VMIN_MNOZNIK_ZYRO, VMAX_MNOZNIK_ZYRO, VDOM_MNOZNIK_ZYRO);	//wzmocnienie osi żyroskopu 2

			cBłąd |= CzytajFramFloatZWalidacja(FAH_AKCEL1X_PRZES, &fPrzesunięcieAkcel1[n], VMIN_PRZES_ACEL, VMAX_PRZES_ACEL, VDOM_PRZES_ACEL);		//kalibrację przesuniecia zera akcelerometrów
			cBłąd |= CzytajFramFloatZWalidacja(FAH_AKCEL2X_PRZES, &fPrzesunięcieAkcel2[n], VMIN_PRZES_ACEL, VMAX_PRZES_ACEL, VDOM_PRZES_ACEL);
		}

		//odczytaj kalibrację czujników ciśnienia różnicowego i licz charakterystykę. Używana jest temperatura żyroskopu 1
		cBłąd |= CzytajFramFloatZWalidacja(FAH_CISN_ROZN1_ZIM, &fOffsetCisnRoz1Z, VMIN_SKLADNIK_PDIF, VMAX_SKLADNIK_PDIF, VDOM_SKLADNIK_PDIF);		//offset czujnika różnicowego 1 na zimno
		cBłąd |= CzytajFramFloatZWalidacja(FAH_CISN_ROZN1_POK, &fOffsetCisnRoz1P, VMIN_SKLADNIK_PDIF, VMAX_SKLADNIK_PDIF, VDOM_SKLADNIK_PDIF);		//offset czujnika różnicowego 1 w temp pokojowej
		cBłąd |= CzytajFramFloatZWalidacja(FAH_CISN_ROZN1_GOR, &fOffsetCisnRoz1G, VMIN_SKLADNIK_PDIF, VMAX_SKLADNIK_PDIF, VDOM_SKLADNIK_PDIF);		//offset czujnika różnicowego 1 na gorąco
		cBłąd |= ObliczRownanieFunkcjiTemperatury(fOffsetCisnRoz1Z, fOffsetCisnRoz1P, fTemp1[ZIM], fTemp1[POK], &stWspKalTempCzujnRozn1.fAzim, &stWspKalTempCzujnRozn1.fBzim);	//czujnik cisnienia różnicowego 1 na zimno
		cBłąd |= ObliczRownanieFunkcjiTemperatury(fOffsetCisnRoz1P, fOffsetCisnRoz1G, fTemp1[POK], fTemp1[GOR], &stWspKalTempCzujnRozn1.fAgor, &stWspKalTempCzujnRozn1.fBgor);	//czujnik cisnienia różnicowego 1 na gorąco

		cBłąd |= CzytajFramFloatZWalidacja(FAH_CISN_ROZN2_ZIM, &fOffsetCisnRoz2Z, VMIN_SKLADNIK_PDIF, VMAX_SKLADNIK_PDIF, VDOM_SKLADNIK_PDIF);		//offset czujnika różnicowego 2 na zimno
		cBłąd |= CzytajFramFloatZWalidacja(FAH_CISN_ROZN2_POK, &fOffsetCisnRoz2P, VMIN_SKLADNIK_PDIF, VMAX_SKLADNIK_PDIF, VDOM_SKLADNIK_PDIF);		//offset czujnika różnicowego 2 w temp pokojowej
		cBłąd |= CzytajFramFloatZWalidacja(FAH_CISN_ROZN2_GOR, &fOffsetCisnRoz2G, VMIN_SKLADNIK_PDIF, VMAX_SKLADNIK_PDIF, VDOM_SKLADNIK_PDIF);		//offset czujnika różnicowego 2 na gorąco
		cBłąd |= ObliczRownanieFunkcjiTemperatury(fOffsetCisnRoz2Z, fOffsetCisnRoz2P, fTemp1[ZIM], fTemp1[POK], &stWspKalTempCzujnRozn2.fAzim, &stWspKalTempCzujnRozn2.fBzim);	//czujnik cisnienia różnicowego 2 na zimno
		cBłąd |= ObliczRownanieFunkcjiTemperatury(fOffsetCisnRoz2P, fOffsetCisnRoz2G, fTemp1[POK], fTemp1[GOR], &stWspKalTempCzujnRozn2.fAgor, &stWspKalTempCzujnRozn2.fBgor);	//czujnik cisnienia różnicowego 2 na gorąco

		cBłąd |= CzytajFramFloatZWalidacja(FAH_MNOZNIK_CISN_BEZWZGL1, &fMnożnikCiśn[0], VMIN_MNOZNIK_PABS, VMAX_MNOZNIK_PABS, VDOM_MNOZNIK_PAB);		//mnożnik wartości czujnika ciśnienia bezwzględnego
		cBłąd |= CzytajFramFloatZWalidacja(FAH_MNOZNIK_CISN_BEZWZGL2, &fMnożnikCiśn[1], VMIN_MNOZNIK_PABS, VMAX_MNOZNIK_PABS, VDOM_MNOZNIK_PAB);		//mnożnik wartości czujnika ciśnienia bezwzględnego
		cBłąd |= CzytajFramFloatZWalidacja(FAH_MNOZNIK_CISN_BEZWZGL3, &fMnożnikCiśn[2], VMIN_MNOZNIK_PABS, VMAX_MNOZNIK_PABS, VDOM_MNOZNIK_PAB);		//mnożnik wartości czujnika ciśnienia bezwzględnego
	}
	while (cBłąd && --chLiczbaPowtorzen);	//w przypadku jakiegokolwiek błędu powtórz całość
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// wykonuje czynności pomiarowe dla układów znajdujących się na module
// Parametry:
// [we] chGniazdo - numer gniazda, w którym siedzi moduł
// [we-wy] *pchStanIOwy - wskaźnik na stan linii IO na modułach
// Zwraca: kod błędu
// Czas wykonania:
////////////////////////////////////////////////////////////////////////////////
uint8_t ObslugaModuluI2P(uint8_t cGniazdo, uint8_t* cStanIOwy)
{
	uint8_t cBłąd, cBłądRoboczy;
	uint32_t nZastanaKonfiguracja_SPI_CFG1;
	uint8_t cIndeksProbki;

	//Ponieważ zegar SPI = 40MHz a układy mogą pracować z prędkością max 10MHz, przy każdym dostępie przestaw dzielnik zegara na 4
	nZastanaKonfiguracja_SPI_CFG1 = hspi2.Instance->CFG1;	//zachowaj nastawy konfiguracji SPI
	hspi2.Instance->CFG1 &= ~SPI_BAUDRATEPRESCALER_256;		//maska preskalera
	hspi2.Instance->CFG1 |= SPI_BAUDRATEPRESCALER_4;

	//ustaw adres A2 = 0 zrobiony z linii MOD_IOx1 modułu
	switch (cGniazdo)
	{
	case ADR_MOD1: 	*cStanIOwy &= ~MIO11;	break;
	case ADR_MOD2:	*cStanIOwy &= ~MIO21;	break;
	case ADR_MOD3:	*cStanIOwy &= ~MIO31;	break;
	case ADR_MOD4:	*cStanIOwy &= ~MIO41;	break;
	}

	cBłąd = WyslijDaneExpandera(*cStanIOwy);	//czas 4800-6200us;	930-1250us
	cBłąd |= UstawDekoderModulow(cGniazdo);			//ustaw adres dekodera modułów, ponieważ użycie expandera przestawia adres

	cBłądRoboczy = UstawAdresNaModule(ADR_MIIP_MS5611);		//ustaw adres na module A0..1
	if (cBłądRoboczy == BLAD_OK)
	{
		cBłądRoboczy = ObslugaMS5611();
		if (cBłądRoboczy != BLAD_ZA_KROTKI_CZAS)			//kod błędu BLAD_ZA_KROTKI_CZAS nie jest formalnym błędem, więc nie raportuj go w górę
			cBłąd |= cBłądRoboczy;
	}
	else
		cBłąd |= cBłądRoboczy;

	cBłądRoboczy = UstawAdresNaModule(ADR_MIIP_BMP581);		//ustaw adres na module A0..1
	if (cBłądRoboczy == BLAD_OK)
	{
		cBłądRoboczy = ObslugaBMP581();
		if (cBłądRoboczy != BLAD_ZA_KROTKI_CZAS)			//kod błędu BLAD_ZA_KROTKI_CZAS nie jest formalnym błędem, więc nie raportuj go w górę
			cBłąd |= cBłądRoboczy;
	}
	else
		cBłąd |= cBłądRoboczy;

	cBłądRoboczy = UstawAdresNaModule(ADR_MIIP_ICM42688);	//ustaw adres na module A0..1
	if (cBłądRoboczy == BLAD_OK)
		cBłąd |= ObslugaICM42688();
	else
		cBłąd |= cBłądRoboczy;

	cBłądRoboczy = UstawAdresNaModule(ADR_MIIP_LSM6DSV);	//ustaw adres na module A0..1
	if (cBłądRoboczy == BLAD_OK)
		cBłąd |= ObslugaLSM6DSV();
	else
		cBłąd |= cBłądRoboczy;

	//napełnij bufor szybkiego IMU dla FFT
	cIndeksProbki = uDaneCM4.dane.stSzybkieIMU.cIndeksProbki;
	for (uint8_t n=0; n<3; n++)
	{
		uDaneCM4.dane.stSzybkieIMU.fAkcel[cIndeksProbki][n] = uDaneCM4.dane.fAkcel1[n];
		uDaneCM4.dane.stSzybkieIMU.fZyro[cIndeksProbki][n] = uDaneCM4.dane.fZyroKal1[n];
	}
	cIndeksProbki++;
	cIndeksProbki &= MASKA_BUFORA_IMU;
	uDaneCM4.dane.stSzybkieIMU.cIndeksProbki = cIndeksProbki;
	//HAL_GPIO_TogglePin(GPIOI, GPIO_PIN_10);			//kanał serw 7 skonfigurowany jako IO

	if (uDaneCM4.dane.nZainicjowano & (INIT_TRWA_KAL_ZYRO_ZIM | INIT_TRWA_KAL_ZYRO_POK | INIT_TRWA_KAL_ZYRO_GOR))
		KalibrujZeroZyroskopu();

	//termostatuj moduł uśrednioną temperaturą obu czujników IMU a jeżeli nie ma obu to chociaż jednego
	uint8_t cLiczbaTermometrow = 0;
	float fTemeratura = 0.0f;

	for (uint8_t n=TEMP_IMU1; n<=TEMP_IMU2; n++)
	{
		if ((uDaneCM4.dane.fTemper[n] > TEMPERATURA_MIN_OK) && (uDaneCM4.dane.fTemper[n] < TEMPERATURA_MAX_OK))
		{
			fTemeratura += uDaneCM4.dane.fTemper[n];
			cLiczbaTermometrow++;
		}
	}
	if (cLiczbaTermometrow > 1)
		fTemeratura /= cLiczbaTermometrow;

	fTemeraturaTermostatu = (3*fTemeraturaTermostatu + fTemeratura)/4;
	if (fTemeraturaTermostatu > 0.0f)
		Termostat(cGniazdo, cStanIOwy, fTemeraturaTermostatu);	//termostat zwraca stan linii grzałki ale sam jej nie ustawia

	//ustaw linię grzałki i adres A2 = 1 zrobiony z linii Ix1 modułu
	switch (cGniazdo)
	{
	case ADR_MOD1: 	*cStanIOwy |= MIO11;	break;
	case ADR_MOD2:	*cStanIOwy |= MIO21;	break;
	case ADR_MOD3:	*cStanIOwy |= MIO31;	break;
	case ADR_MOD4:	*cStanIOwy |= MIO41;	break;
	}
	cBłąd = WyslijDaneExpandera(*cStanIOwy);	//ustaw stan linii A2 i grzałki

	// Układ ND130 pracujacy na magistrali SPI ma okres zegara 6us co odpowiada częstotliwości 166kHz
	hspi2.Instance->CFG1 |= SPI_BAUDRATEPRESCALER_256;	//przestaw zegar na 40MHz / 256 = 156kHz
	UstawAdresNaModule(ADR_MIIP_ND130);				//ustaw adres A0..1
	cBłąd |= ObslugaND130();
	if (cBłąd == BLAD_TIMEOUT)
	{
		UstawAdresNaModule(ADR_MIIP_RES_ND130);	//wejście resetujące ND130
		HAL_Delay(1);	//resetuj układ
	}

	hspi2.Instance->CFG1 = nZastanaKonfiguracja_SPI_CFG1;	//przywróc poprzednie nastawy
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Oblicza równanie prostej linearyzującej zmianę przesunięcia zera żyroskopu w funkcji temperatury
// Parametry:
// [we] fPrzes1, fPrzes2 - wartości przesunięcia żyroskopów
// [we] fTemp1, fTemp2 - temperatury [K]
// [wy] *fA, *fB - wspóczynniki równania prostej
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t ObliczRownanieFunkcjiTemperatury(float fPrzes1, float fPrzes2, float fTemp1, float fTemp2, float *fA, float *fB)
{
	uint8_t cBłąd = BLAD_OK;
	float fdTemp, fdPrzes;
	//Uwaga! We wzorze liczenia dryftu temperatura jest w mianowniku, więc skala nie może być w stopniach Celsjusza gdyż wystąpi dzielenie przez zero,
	//a wcześniej dzielenie przez bardzo małą wartość, co powoduje że charakterystyka strzela do nieskończonosci.
	//Temperaturę trzeba przeliczyć na Kelviny
	//fTemp1 += KELVIN;
	//fTemp2 += KELVIN;

	//układ równań prostych w postaci kierunkowej:
	//fPrzes1 = A * temperatura1 + B
	//fPrzes2 = A * temperatura2 + B
	//po odjeciu stronami: fPrzes1 - fPrzes2 =  temperatura1 * A - temperatura2 * A
	//A = (fPrzes1 - fPrzes2) / (temperatura1 - temperatura2)
	fdTemp = fTemp1 - fTemp2;
	fdPrzes = fPrzes1 - fPrzes2;

	if ((fdTemp == 0.0f) || (isnan(fdTemp)) || (isnan(fdPrzes)))
	{
		*fA = 0.0f;
		cBłąd = BLAD_ZLE_DANE;
	}
	else
		//*fA = (fPrzes1 - fPrzes2) / (fTemp1 - fTemp2);
		*fA = fdPrzes / fdTemp;

	//B wyznaczamy z pierwszego równania: B = fPrzes1 - A * temperatura1
	if ((fTemp1 == 0.0f) || (isnan(fTemp1)))
	{
		*fB = 0.0f;
		cBłąd = BLAD_ZLE_DANE;
	}
	else
		*fB = fPrzes1 - (*fA * fTemp1);

	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Oblicza wartość offsetu dla czujnika 3-osiowego dla danej temperatury na podstawie równania prostej linearyzującej zmianę offsetu żyroskopu w funkcji temperatury
// Parametry:
// [we] stWsp struktura z wartościami współczynników równania prostych
// [we] fTemp - temperatura żyroskopu [K]
// [wy] *fOffset[3] - obliczone wartości offsetu dla wszystkich osi
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
void ObliczWspTemperaturowy3(WspRownProstej3_t stWsp, float fTemp, float *fPrzesZera)
{
	if (fTemp > stWsp.fTempPok)
	{
		for (uint8_t n=0; n<3; n++)
			*(fPrzesZera + n) = stWsp.fAgor[n] * fTemp + stWsp.fBgor[n];
	}
	else
	{
		for (uint8_t n=0; n<3; n++)
			*(fPrzesZera + n) = stWsp.fAzim[n] * fTemp + stWsp.fBzim[n];
	}
}



////////////////////////////////////////////////////////////////////////////////
// Oblicza wartość offsetu dla czujnika 1 wymiarowego dla danej temperatury na podstawie równania prostej linearyzującej zmianę offsetu żyroskopu w funkcji temperatury
// Parametry:
// [we] stWsp struktura z wartościami współczynników równania prostych
// [we] fTemp - temperatura żyroskopu [K]
// Zwraca: obliczone wartości offsetu
////////////////////////////////////////////////////////////////////////////////
float ObliczWspTemperaturowy1(WspRownProstej1_t stWsp, float fTemp)
{
	float fPrzesZera;

	if (fTemp > stWsp.fTempPok)
		fPrzesZera = stWsp.fAgor * fTemp + stWsp.fBgor;
	else
		fPrzesZera = stWsp.fAzim * fTemp + stWsp.fBzim;
	return fPrzesZera;
}



////////////////////////////////////////////////////////////////////////////////
// Liczy wysokość barometryczną na podstawie ciśnienia i temperatury
// Parametry:
//  fP - ciśnienie na mierzonej wysokości [Pa]	jednostka ciśnienia jest dowolna, byle taka sama dla obu ciśnień
//  fP0 - ciśnienie na poziomie odniesienia [Pa]
//  fTemp - temperatura [K)
// Zwraca: obliczoną wysokość
////////////////////////////////////////////////////////////////////////////////
float WysokoscBarometryczna(float fP, float fP0, float fTempK)
{
	//funkcja bazuje na wzorze barometrycznym: https://pl.wikipedia.org/wiki/Wz%C3%B3r_barometryczny
	//P = P0 * e^(-(u*g*h)/(R*T))	/:P0
	//P/P0 = e^(-(u*g*h)/(R*T))		/ln
	//ln(P/P0) = -(u*g*h)/(R*T)		/*R*T
	//ln(P/P0) * R*T = -u*g*h		/:-u*g
	//h = ln(P/P0) * R*T / (-u*g)

	return logf(fP/fP0) * STALA_GAZOWA_R * fTempK / (-1 * MASA_MOLOWA_POWIETRZA * PRZYSPIESZENIE_ZIEMSKIE);
}



////////////////////////////////////////////////////////////////////////////////
// Liczy ciśnienie barometryczne na podstawie wysokości i temperatury: wzór barometryczny: https://pl.wikipedia.org/wiki/Wz%C3%B3r_barometryczny
// Parametry:
//  fWysokosc - wysokość [m]
//  fP0 - ciśnienie na poziome odniesienia [Pa]
//  fTemp - temperatura [K)
// Zwraca: obliczoną wysokość
////////////////////////////////////////////////////////////////////////////////
float CisnienieBarometryczne(float fWysokosc, float fP0, float fTemp)
{
	//P = P0 * e^(-(u*g*h)/(R*T))
	return fP0 * expf(-1 * MASA_MOLOWA_POWIETRZA * PRZYSPIESZENIE_ZIEMSKIE * fWysokosc / (STALA_GAZOWA_R * fTemp));
}



////////////////////////////////////////////////////////////////////////////////
// Rozpoczyna kalibrację żyroskopów i czujników ciśnienia różnicowego
// Parametry: chRodzajKalib - rodzaj kalibracji
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
uint8_t RozpocznijKalibracjeZeraZyroskopu(uint8_t chRodzajKalib)
{
	float fTemperatura;

	//sprawdź czy kalibracja już trwa jeżeli tak, to nie zaczynaj kolejnej przed zakończeniem obecnej
	if (uDaneCM4.dane.nZainicjowano & (INIT_TRWA_KAL_ZYRO_ZIM | INIT_TRWA_KAL_ZYRO_POK | INIT_TRWA_KAL_ZYRO_GOR))
		return BLAD_OK;

	fTemperatura = (uDaneCM4.dane.fTemper[TEMP_IMU1] + uDaneCM4.dane.fTemper[TEMP_IMU2]) / 2;
	uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_OK;

	switch (chRodzajKalib)
	{
	case POL7_KALIBRUJ_ZYRO_ZIM:
		if (fTemperatura < TEMP_KAL_ZIMNO - TEMP_KAL_ODCHYLKA)
		{
			uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZA_ZIMNO;
			return BLAD_ZA_ZIMNO;
		}
		else
		if (fTemperatura > TEMP_KAL_ZIMNO + TEMP_KAL_ODCHYLKA)
		{
			uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZA_CIEPLO;
			return BLAD_ZA_CIEPLO;
		}
		else
			uDaneCM4.dane.nZainicjowano |= INIT_TRWA_KAL_ZYRO_ZIM ;	//uruchom kalibrację żyroskopów na zimno w +10°C
		break;

	case POL7_KALIBRUJ_ZYRO_POK:
		if (fTemperatura < TEMP_KAL_POKOJ - TEMP_KAL_ODCHYLKA)
		{
			uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZA_ZIMNO;
			return BLAD_ZA_ZIMNO;
		}
		else
		if (fTemperatura > TEMP_KAL_POKOJ + TEMP_KAL_ODCHYLKA)
		{
			uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZA_CIEPLO;
			return BLAD_ZA_CIEPLO;
		}
		else
			uDaneCM4.dane.nZainicjowano |= INIT_TRWA_KAL_ZYRO_POK;		//uruchom kalibrację żyroskopów w temperaturze pokojowej 25°C
		break;

	case POL7_KALIBRUJ_ZYRO_GOR:
		if (fTemperatura < TEMP_KAL_GORAC - TEMP_KAL_ODCHYLKA)
		{
			uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZA_ZIMNO;
			return BLAD_ZA_ZIMNO;
		}
		else
		if (fTemperatura > TEMP_KAL_GORAC + TEMP_KAL_ODCHYLKA)
		{
			uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZA_CIEPLO;
			return BLAD_ZA_CIEPLO;
		}
		else
			uDaneCM4.dane.nZainicjowano |= INIT_TRWA_KAL_ZYRO_GOR;		//uruchom kalibrację żyroskopów na gorąco 40°C
		break;

	default: return BLAD_ZLE_POLECENIE;
	}

	for (uint8_t n=0; n<3; n++)
	{
		dSuma1[n] = 0.0;
		dSuma2[n] = 0.0;
	}
	fSumaCisn[0] = 0.0;
	uDaneCM4.dane.uRozne.U16[POSTEP_PROCESU_U16] = CZAS_KALIBRACJI;
	return BLAD_OK;
}



////////////////////////////////////////////////////////////////////////////////
// Wykonaj kalibrację wzmocnienia żyroskopów  i zapisz współczynnik kalibracji
// Parametry: chRodzajKalib - rodzaj kalibracji
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
uint8_t KalibracjaWzmocnieniaZyro(uint8_t cRodzajKalib)
{
	//uDaneCM4.dane.nZainicjowano |= INIT_TRWA_KAL_WZM_ZYRO;	//trwa kalibracja, w tym czasie wyłącz zawijanie katów do +-Pi
	switch (cRodzajKalib)
	{
	case POL7_KALIBRUJ_ZYRO_WZMP:	//kalibruj wzmocnienia żyroskopów P
		if ((uDaneCM4.dane.nZainicjowano & INIT_WYK_KAL_WZM_ZYRO) != INIT_WYK_KAL_WZM_ZYRO)
		{
			fMnożnikŻyro1[0] = OBR_KAL_WZM * 2 * M_PI  / fabsf(uDaneCM4.dane.fKątZyro1[0]);
			if ((fMnożnikŻyro1[0] > VMIN_MNOZNIK_ZYRO) && (fMnożnikŻyro1[0] < VMAX_MNOZNIK_ZYRO))
			{
				ZapiszFramFloat(FAH_ZYRO1P_WZMOC, fMnożnikŻyro1[0]);
				uDaneCM4.dane.nZainicjowano |= INIT_WYK_KAL_WZM_ZYRO;
				uDaneCM4.dane.uRozne.f32[0] = fMnożnikŻyro1[0];	//przekaż wartości kalibracji
			}
			else
			{
				uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZLE_OBLICZENIA;
				return BLAD_OK;
			}

			fMnożnikŻyro2[0] = OBR_KAL_WZM * 2 * M_PI  / fabsf(uDaneCM4.dane.fKątZyro2[0]);
			if ((fMnożnikŻyro2[0] > VMIN_MNOZNIK_ZYRO) && (fMnożnikŻyro2[0] < VMAX_MNOZNIK_ZYRO))
			{
				ZapiszFramFloat(FAH_ZYRO2P_WZMOC, fMnożnikŻyro2[0]);
				uDaneCM4.dane.nZainicjowano |= INIT_WYK_KAL_WZM_ZYRO;
				uDaneCM4.dane.uRozne.f32[1] = fMnożnikŻyro2[0];
			}
			else
			{
				uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZLE_OBLICZENIA;
				return BLAD_OK;
			}
			uDaneCM4.dane.uRozne.f32[2] = CzytajFramFloat(FAH_ZYRO1P_WZMOC);	//przekaż wartości bieżącej kalibracji
			uDaneCM4.dane.uRozne.f32[3] = CzytajFramFloat(FAH_ZYRO2P_WZMOC);
		}
		break;


	case POL7_KALIBRUJ_ZYRO_WZMQ:	//kalibruj wzmocnienia żyroskopów Q
		if ((uDaneCM4.dane.nZainicjowano & INIT_WYK_KAL_WZM_ZYRO) != INIT_WYK_KAL_WZM_ZYRO)
		{
			fMnożnikŻyro1[1] = OBR_KAL_WZM * 2 * M_PI  / fabsf(uDaneCM4.dane.fKątZyro1[1]);
			if ((fMnożnikŻyro1[1] > VMIN_MNOZNIK_ZYRO) && (fMnożnikŻyro1[1] < VMAX_MNOZNIK_ZYRO))
			{
				ZapiszFramFloat(FAH_ZYRO1Q_WZMOC, fMnożnikŻyro1[1]);
				uDaneCM4.dane.nZainicjowano |= INIT_WYK_KAL_WZM_ZYRO;
				uDaneCM4.dane.uRozne.f32[0] = fMnożnikŻyro1[1];	//przekaż wartości kalibracji
			}
			else
			{
				uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZLE_OBLICZENIA;
				return BLAD_OK;
			}

			fMnożnikŻyro1[1] = OBR_KAL_WZM * 2 * M_PI  / fabsf(uDaneCM4.dane.fKątZyro2[1]);
			if ((fMnożnikŻyro1[1] > VMIN_MNOZNIK_ZYRO) && (fMnożnikŻyro1[1] < VMAX_MNOZNIK_ZYRO))
			{
				ZapiszFramFloat(FAH_ZYRO2Q_WZMOC, fMnożnikŻyro1[1]);
				uDaneCM4.dane.nZainicjowano |= INIT_WYK_KAL_WZM_ZYRO;
				uDaneCM4.dane.uRozne.f32[1] = fMnożnikŻyro1[1];
			}
			else
			{
				uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZLE_OBLICZENIA;
				return BLAD_OK;
			}
		}
		uDaneCM4.dane.uRozne.f32[2] = CzytajFramFloat(FAH_ZYRO1Q_WZMOC);	//przekaż wartości bieżącej kalibracji
		uDaneCM4.dane.uRozne.f32[3] = CzytajFramFloat(FAH_ZYRO2Q_WZMOC);
		break;

	case POL7_KALIBRUJ_ZYRO_WZMR:	//kalibruj wzmocnienia żyroskopów R
		if ((uDaneCM4.dane.nZainicjowano & INIT_WYK_KAL_WZM_ZYRO) != INIT_WYK_KAL_WZM_ZYRO)
		{
			fMnożnikŻyro1[2] = OBR_KAL_WZM * 2 * M_PI  / fabsf(uDaneCM4.dane.fKątZyro1[2]);
			if ((fMnożnikŻyro1[2] > VMIN_MNOZNIK_ZYRO) && (fMnożnikŻyro1[2] < VMAX_MNOZNIK_ZYRO))
			{
				ZapiszFramFloat(FAH_ZYRO1R_WZMOC, fMnożnikŻyro1[2]);
				uDaneCM4.dane.nZainicjowano |= INIT_WYK_KAL_WZM_ZYRO;
				uDaneCM4.dane.uRozne.f32[0] = fMnożnikŻyro1[2];	//przekaż wartości kalibracji
			}
			else
			{
				uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZLE_OBLICZENIA;
				return BLAD_OK;
			}

			fMnożnikŻyro2[2] = OBR_KAL_WZM * 2 * M_PI  / fabsf(uDaneCM4.dane.fKątZyro2[2]);
			if ((fMnożnikŻyro2[2] > VMIN_MNOZNIK_ZYRO) && (fMnożnikŻyro2[2] < VMAX_MNOZNIK_ZYRO))
			{
				ZapiszFramFloat(FAH_ZYRO2R_WZMOC, fMnożnikŻyro2[2]);
				uDaneCM4.dane.nZainicjowano |= INIT_WYK_KAL_WZM_ZYRO;
				uDaneCM4.dane.uRozne.f32[1] = fMnożnikŻyro2[2];
			}
			else
			{
				uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_ZLE_OBLICZENIA;
				return BLAD_OK;
			}
		}
		uDaneCM4.dane.uRozne.f32[2] = CzytajFramFloat(FAH_ZYRO1R_WZMOC);	//przekaż wartości bieżącej kalibracji
		uDaneCM4.dane.uRozne.f32[3] = CzytajFramFloat(FAH_ZYRO2R_WZMOC);
		break;

	case POL7_ZERUJ_CALKE_ZYRO:		//zeruje całkę prędkosci katowej żyroskopów przed kalibracją wzmocnienia
		for (uint16_t n=0; n<3; n++)
		{
			uDaneCM4.dane.fKątZyro1[n] = 0.0f;
			uDaneCM4.dane.fKątZyro2[n] = 0.0f;
		}
		uDaneCM4.dane.uRozne.f32[0] = 0.0f;
		uDaneCM4.dane.uRozne.f32[1] = 0.0f;
		uDaneCM4.dane.nZainicjowano &= ~INIT_WYK_KAL_WZM_ZYRO;	//nie jest zainicjowane
		break;

	default: return BLAD_ZLE_POLECENIE;
	}

	//uDaneCM4.dane.uRozne.U8[30] = chRodzajKalib;	//zwróć potwierdzenie że znajduje się w danym etapie
	return BLAD_OK;
}



////////////////////////////////////////////////////////////////////////////////
// Wykonuje kalibrację przesunięcia zera żyroskopów i czujnika różnicowego, nastepnie zapisuje wynik we FRAM
// Parametry: sCzasKalibracji - czas liczny w kwantach obiegu pętli głównej
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t KalibrujZeroZyroskopu(void)
{
	if (uDaneCM4.dane.uRozne.U16[POSTEP_PROCESU_U16])
		uDaneCM4.dane.uRozne.U16[POSTEP_PROCESU_U16]--;

	if (uDaneCM4.dane.nZainicjowano & (INIT_TRWA_KAL_ZYRO_ZIM | INIT_TRWA_KAL_ZYRO_POK | INIT_TRWA_KAL_ZYRO_GOR))	//jeżeli trwa którakolwiek z kalibracji
	{
		for (uint8_t n=0; n<3; n++)
		{
			dSuma1[n] += uDaneCM4.dane.fZyroSur1[n];
			dSuma2[n] += uDaneCM4.dane.fZyroSur2[n];
		}
		fSumaCisn[0] += uDaneCM4.dane.fCisnRozn[0];

		if (uDaneCM4.dane.uRozne.U16[POSTEP_PROCESU_U16] == 0)
		{
			for (uint8_t n=0; n<3; n++)
			{
				if (uDaneCM4.dane.nZainicjowano & INIT_TRWA_KAL_ZYRO_ZIM)
				{
					ZapiszFramFloat(FAH_ZYRO1_X_PRZ_ZIM+(4*n), dSuma1[n] / CZAS_KALIBRACJI);	//zapisz do FRAM jako liczbę float zajmującą 4 bajty
					ZapiszFramFloat(FAH_ZYRO2_X_PRZ_ZIM+(4*n), dSuma2[n] / CZAS_KALIBRACJI);
				}
				else
				if (uDaneCM4.dane.nZainicjowano & INIT_TRWA_KAL_ZYRO_POK)
				{
					ZapiszFramFloat(FAH_ZYRO1_X_PRZ_POK+(4*n), dSuma1[n] / CZAS_KALIBRACJI);	//zapisz do FRAM jako liczbę float zajmującą 4 bajty
					ZapiszFramFloat(FAH_ZYRO2_X_PRZ_POK+(4*n), dSuma2[n] / CZAS_KALIBRACJI);
				}
				else
				if (uDaneCM4.dane.nZainicjowano & INIT_TRWA_KAL_ZYRO_GOR)
				{
					ZapiszFramFloat(FAH_ZYRO1_X_PRZ_GOR+(4*n), dSuma1[n] / CZAS_KALIBRACJI);	//zapisz do FRAM jako liczbę float zajmującą 4 bajty
					ZapiszFramFloat(FAH_ZYRO2_X_PRZ_GOR+(4*n), dSuma2[n] / CZAS_KALIBRACJI);
				}
			}

			//zapisz temperatury i dane czujnika różnicowego
			if (uDaneCM4.dane.nZainicjowano & INIT_TRWA_KAL_ZYRO_ZIM)
			{
				ZapiszFramFloat(FAH_ZYRO1_TEMP_ZIM, uDaneCM4.dane.fTemper[TEMP_IMU1]);
				ZapiszFramFloat(FAH_ZYRO2_TEMP_ZIM, uDaneCM4.dane.fTemper[TEMP_IMU2]);
				ZapiszFramFloat(FAH_CISN_ROZN1_ZIM, fSumaCisn[0] / CZAS_KALIBRACJI);		//4F korekcja czujnika ciśnienia różnicowego 1 na zimno
			}
			else
			if (uDaneCM4.dane.nZainicjowano & INIT_TRWA_KAL_ZYRO_POK)
			{
				ZapiszFramFloat(FAH_ZYRO1_TEMP_POK, uDaneCM4.dane.fTemper[TEMP_IMU1]);
				ZapiszFramFloat(FAH_ZYRO2_TEMP_POK, uDaneCM4.dane.fTemper[TEMP_IMU2]);
				ZapiszFramFloat(FAH_CISN_ROZN1_POK, fSumaCisn[0] / CZAS_KALIBRACJI);	//4F korekcja czujnika ciśnienia różnicowego 1 w 25°C
			}
			else
			if (uDaneCM4.dane.nZainicjowano & INIT_TRWA_KAL_ZYRO_GOR)
			{
				ZapiszFramFloat(FAH_ZYRO1_TEMP_GOR, uDaneCM4.dane.fTemper[TEMP_IMU1]);
				ZapiszFramFloat(FAH_ZYRO2_TEMP_GOR, uDaneCM4.dane.fTemper[TEMP_IMU2]);
				ZapiszFramFloat(FAH_CISN_ROZN1_GOR, fSumaCisn[0] / CZAS_KALIBRACJI);	//4F korekcja czujnika ciśnienia różnicowego 1 na gorąco
			}
			uDaneCM4.dane.nZainicjowano &= ~(INIT_TRWA_KAL_ZYRO_ZIM | INIT_TRWA_KAL_ZYRO_POK | INIT_TRWA_KAL_ZYRO_GOR);	//wyłącz kalibrację
			InicjujModulI2P();	//przelicz współczynniki
		}
	}
	return BLAD_OK;
}



////////////////////////////////////////////////////////////////////////////////
// Wykonuje kalibrację skalowania ciśnienia czujników ciśnienia bezwzglednego odniesionych do wzorca wysokości.
// Uśrednia początkowe i końcowe ciśnienie oraz temperaturę  w 2etapowym procesie kalibracji
// Po zsumowaniu n=CZAS_KALIBRACJI pomiarów w zmiennych dSuma1[3] i dSuma2[3]
// Kolejność pomiaru ciśnień jest dowolna: jako P0 biorę ciśnienie większe a różnica jest liczbą bezwzgledną
// Parametry:
// fCisnienie1, fCisnienie23 fCisnienie3 - ciśnienia do uśredniania
// fTemp - temperatura do uśredniania
// chPrzebieg - wskazuje czy uśredniamy ciśnienie początku (0) czy końca (1) kalibracji
// sLicznik - czas liczny w kwantach obiegu pętli głównej
// uDaneCM4.dane.uRozne.f32[0] - pierwsze uśrednione ciśnienie czujnika 1
// uDaneCM4.dane.uRozne.f32[1] - pierwsze uśrednione ciśnienie czujnika 2
// uDaneCM4.dane.uRozne.f32[2] - pierwsze uśrednione ciśnienie czujnika 3
// uDaneCM4.dane.uRozne.f32[3] - drugie uśrednione ciśnienie czujnika 1
// uDaneCM4.dane.uRozne.f32[4] - drugie uśrednione ciśnienie czujnika 2
// uDaneCM4.dane.uRozne.f32[5] - drugie uśrednione ciśnienie czujnika 3
// uDaneCM4.dane.uRozne.f32[6] - współczynnik skalowania czujnika 1
// uDaneCM4.dane.uRozne.f32[7] - współczynnik skalowania czujnika 2
// uDaneCM4.dane.uRozne.f32[8] - współczynnik skalowania czujnika 3
// Zwraca: kod błędu ERR_DONE gdy gotowe, BLAD_OK w trakcie pracy
////////////////////////////////////////////////////////////////////////////////
uint8_t KalibrujCisnienie(float fCisnienie1, float fCisnienie2, float fCisnienie3, float fTemp, uint16_t sLicznik, uint8_t cPrzebieg)
{
	uint8_t cBłąd = BLAD_OK;
	float fSredCisn1[LICZBA_CZUJ_CISN], fSredCisn2[LICZBA_CZUJ_CISN];

	//wstępne inicjowanie procesu
	if (cPrzebieg == 0xFF)
	{
		for (uint8_t n=0; n<4; n++)
			uDaneCM4.dane.uRozne.f32[n] = 0;	//wyczyść ewentualne wcześniejsze dane

		for (uint8_t n=0; n<LICZBA_CZUJ_CISN; n++)
			uDaneCM4.dane.uRozne.f32[n+4] = fMnożnikCiśn[n];	//ustaw bieżący współczynnik skalowania

		for (uint8_t n=0; n<3; n++)
		{
			dSuma1[n] = 0.0;		//inicjuj zmienne do przechowywania sumy ciśnień i temperatury
			dSuma2[n] = 0.0;
		}
	}

	//dopóki proces nie jest skończony to sumuj pomiary w zmiennej po podwójnej precyzji
	if (sLicznik < CZAS_KALIBRACJI)
	{
		if (cPrzebieg)
		{
			dSuma2[0] += (double)fCisnienie1;
			dSuma2[1] += (double)fCisnienie2;
			dSuma2[2] += (double)fCisnienie3;
			dSuma2[3] += (double)fTemp;			//temperatura [K]
			for (uint8_t n=0; n<LICZBA_CZUJ_CISN; n++)
				uDaneCM4.dane.uRozne.f32[n+2] = (float)(dSuma2[n] / (sLicznik + 1));
		}
		else
		{
			dSuma1[0] += (double)fCisnienie1;
			dSuma1[1] += (double)fCisnienie2;
			dSuma1[2] += (double)fCisnienie3;
			dSuma1[3] += (double)fTemp;
			for (uint8_t n=0; n<LICZBA_CZUJ_CISN; n++)
				uDaneCM4.dane.uRozne.f32[n+0] = (float)(dSuma1[n] / (sLicznik + 1));
		}
	}
	else
		cBłąd = BLAD_GOTOWE;		//jeżeli zebrano tyle co trzeba to przestań sumować i zwróć kod zakończenia

	//za drugim przebiegiem gdy są już uśrednione oba ciśnienia można policzyć finalne współczynniki skalowania kalibracji
	if ((sLicznik == CZAS_KALIBRACJI - 1) && cPrzebieg)
	{
		float fCisnWzorcowe[LICZBA_CZUJ_CISN];	//teoretyczne ciśnienie P1 na wysokości 27m względem obecnego P0
		float fdCisn, fdWzorc;	//różnica ciśnień rzeczywistych i wzorcowych
		float fRoboczyMnożnikCiśn[LICZBA_CZUJ_CISN];

		fTemp = (float)((dSuma1[2] + dSuma2[2]) / ( 2 *CZAS_KALIBRACJI));		//średnia temperatura z obu pomiarów

		for (uint8_t n=0; n<LICZBA_CZUJ_CISN; n++)
		{
			fSredCisn1[n] = (float)(dSuma1[n] / CZAS_KALIBRACJI);
			fSredCisn2[n] = (float)(dSuma2[n] / CZAS_KALIBRACJI);

			//jako ciśnienie P0 weź to które jest wyższe
			if (fSredCisn1[n] > fSredCisn2[n])
			{
				fCisnWzorcowe[n] = CisnienieBarometryczne(WYSOKOSC10PIETER, fSredCisn1[n], fTemp);
				fRoboczyMnożnikCiśn[n] = fCisnWzorcowe[n] / fSredCisn2[n];
			}
			else
			{
				fCisnWzorcowe[n] = CisnienieBarometryczne(WYSOKOSC10PIETER, fSredCisn2[n], fTemp);
				fRoboczyMnożnikCiśn[n] = fCisnWzorcowe[n] / fSredCisn1[n];
			}

			//sprawdź poprawność współczynnika aby nie zapisywać nieprawdziwych danych
			fdCisn = fabs(fSredCisn2[n] - fSredCisn1[n]);	//bezwzględna różnica ciśnień rzeczywistych
			fdWzorc = CisnienieBarometryczne(WYSOKOSC10PIETER, 100000, fTemp) - CisnienieBarometryczne(WYSOKOSC10PIETER, 100000 - fdCisn, fTemp);//Wzorcowa różnica ciśnień dla 27m i P0=1000 hPa

			if ((fdCisn > (0.75f * fdWzorc)) && (fdCisn < (1.25f * fdWzorc)))	//kryterium poprawnosci to +/- 25%
			{
				fMnożnikCiśn[n] = fRoboczyMnożnikCiśn[n];										//przepisz roboczy współczynnik do globalnego tylko gdy jest poprawny
				 ZapiszFramFloat(FAH_MNOZNIK_CISN_BEZWZGL1 + n*4, fMnożnikCiśn[n]);			//zapisz do FRAM
			}
			else
				cBłąd = BLAD_ZLE_OBLICZENIA;
			uDaneCM4.dane.uRozne.f32[n+4] = fMnożnikCiśn[n];	//odeślij ewentualnie zmodyfikowany współczynnik globalny
		}
	}
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Znajduje i odsyła do CM7  ekstrema wskazań magnetometru na potrzeby kalibracji przesunięcia
// Parametry: *sMag - wskaźnik na dane z 3 osi magnetometru
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
void ZnajdzEkstremaMagnetometru(float *fMag)
{
	for (uint16_t n=0; n<3; n++)
	{
		if (*(fMag+n) < stMagn.fMin[n])
			stMagn.fMin[n] = *(fMag+n);

		if (*(fMag+n) > stMagn.fMax[n])
			stMagn.fMax[n] = *(fMag+n);

		uDaneCM4.dane.uRozne.f32[2*n+0] = stMagn.fMin[n];
		uDaneCM4.dane.uRozne.f32[2*n+1] = stMagn.fMax[n];
	}
}



////////////////////////////////////////////////////////////////////////////////
// Zeruje znalezione wcześniej ekstrema magnetometru tak aby nowy pomiar rozpoczął się od czytej sytuacji
// Parametry: nic
// Zwraca: BLAD_OK
////////////////////////////////////////////////////////////////////////////////
uint8_t ZerujEkstremaMagnetometru(void)
{
	uint8_t cBłąd = BLAD_OK;

	for (uint16_t n=0; n<3; n++)
	{
		stMagn.fMin[n] = 0.0f;
		stMagn.fMax[n] = 0.0f;
	}
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Liczy i zapisuje przesunięcie zera magnetometru wg wzoru: (max + min) / 2
// Tak uzyskane przesuniecie należy odejmować od bieżących wskazań magnetometru.
// Oraz liczy skalowanie  długości wektora wg  wzoru (2 * DLUGOSC_WEKTORA) / (max - min)
// skalowanie należy mnożyć przez surowy odczyt po przesunięciu zera.
// Parametry: chMagn - indeks układu magnetometru
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t ZapiszKalibracjeMagnetometru(uint8_t cMagn)
{
	uint8_t cBłąd = BLAD_OK;

	for (uint16_t n=0; n<3; n++)
	{
		switch (cMagn)
		{
		case MAG1:
			stKorekcjaMag1.fPrzesunięcie[n] = (stMagn.fMax[n] + stMagn.fMin[n]) / 2;
			ZapiszFramFloat(FAH_MAGN1_SKLADNIK_X + 4*n, stKorekcjaMag1.fPrzesunięcie[n]);
			stKorekcjaMag1.fSkalowanie[n] = (2 * NOMINALNE_MAGN) / (stMagn.fMax[n] - stMagn.fMin[n]);
			ZapiszFramFloat(FAH_MAGN1_MNOZNIK_X + 4*n, stKorekcjaMag1.fSkalowanie[n]);
			break;

		case MAG2:
			stKorekcjaMag2.fPrzesunięcie[n] = (stMagn.fMax[n] + stMagn.fMin[n]) / 2;
			ZapiszFramFloat(FAH_MAGN2_SKLADNIK_X + 4*n, stKorekcjaMag2.fPrzesunięcie[n]);
			stKorekcjaMag2.fSkalowanie[n] = (2 * NOMINALNE_MAGN) / (stMagn.fMax[n] - stMagn.fMin[n]);
			ZapiszFramFloat(FAH_MAGN2_MNOZNIK_X + 4*n, stKorekcjaMag2.fSkalowanie[n]);
			break;

		case MAG3:
			stKorekcjaMag3.fPrzesunięcie[n] = (stMagn.fMax[n] + stMagn.fMin[n]) / 2;
			ZapiszFramFloat(FAH_MAGN3_SKLADNIK_X + 4*n, stKorekcjaMag3.fPrzesunięcie[n]);
			stKorekcjaMag3.fSkalowanie[n] = (2 * NOMINALNE_MAGN) / (stMagn.fMax[n] - stMagn.fMin[n]);
			ZapiszFramFloat(FAH_MAGN3_MNOZNIK_X + 4*n, stKorekcjaMag3.fSkalowanie[n]);
			break;

		default: cBłąd = BLAD_ZLE_DANE; 	break;
		}
	}
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Znajduje o odsyła do CM7  wyniki kalibracji magnetometru
// Parametry: chMagn - indeks układu magnetometru
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
void PobierzKalibracjeMagnetometru(uint8_t cMagn)
{
	extern stKorekcjaMag_t stKorekcjaMag1, stKorekcjaMag2, stKorekcjaMag3;
	switch (cMagn)
	{
	case MAG1:
		for (uint16_t n=0; n<3; n++)
		{
			uDaneCM4.dane.uRozne.f32[2*n+0] = stKorekcjaMag1.fPrzesunięcie[n];
			uDaneCM4.dane.uRozne.f32[2*n+1] = stKorekcjaMag1.fMacierzKor[n][n];
		}
		break;

	case MAG2:
		for (uint16_t n=0; n<3; n++)
		{
			uDaneCM4.dane.uRozne.f32[2*n+0] = stKorekcjaMag2.fPrzesunięcie[n];
			uDaneCM4.dane.uRozne.f32[2*n+1] = stKorekcjaMag2.fMacierzKor[n][n];
		}
		break;

	case MAG3:
		for (uint16_t n=0; n<3; n++)
		{
			uDaneCM4.dane.uRozne.f32[2*n+0] = stKorekcjaMag3.fPrzesunięcie[n];
			uDaneCM4.dane.uRozne.f32[2*n+1] = stKorekcjaMag3.fMacierzKor[n][n];
		}
		break;
	}
}



////////////////////////////////////////////////////////////////////////////////
// Realizuje akcję termostatowania modułu sterując grzałką na MOD_IOx0
// Regulator P steruje wypełnieniem PWM o okresie 100 obiegów pętli
// Parametry:
// [we] chGniazdo - numer gniazda, w którym siedzi moduł
// [we-wy] *pchStanIOwy - wskaźnik na stan linii IO na modułach
// [we] fTemeratura - bieżąca temperatura modułu
// Zwraca: stan linii IO sterującej grzałką
////////////////////////////////////////////////////////////////////////////////
void Termostat(uint8_t cGniazdo, uint8_t* cStanIOwy, float fTemeratura)
{
	if (cLicznikOkresuPWMTermostatu >= OKRES_PWM_TERMOSTATU)	//czy jest początek okresu PWM
	{
		cLicznikOkresuPWMTermostatu = 0;
		float fWypelnieniePWM = fWzmocRegTermostatu * (TEMPERATURA_ZADANA_TERMOSTATU - fTemeratura);

		if (fWypelnieniePWM > OKRES_PWM_TERMOSTATU)
			fWypelnieniePWM = OKRES_PWM_TERMOSTATU;
		if (fWypelnieniePWM < 0)	//nie ma akcji chłodzenia
			fWypelnieniePWM = 0;
		cWypelnieniePWM = (int8_t)fWypelnieniePWM;
	}

	if (cLicznikOkresuPWMTermostatu < cWypelnieniePWM)
	{
		//włącz grzałkę na linii Ix0 modułu
		switch (cGniazdo)
		{
		case ADR_MOD1: 	*cStanIOwy |= MIO10;	break;
		case ADR_MOD2:	*cStanIOwy |= MIO20;	break;
		case ADR_MOD3:	*cStanIOwy |= MIO30;	break;
		case ADR_MOD4:	*cStanIOwy |= MIO40;	break;
		}
	}
	else
	{
		//wyłącz grzałkę na linii Ix0 modułu
		switch (cGniazdo)
		{
		case ADR_MOD1: 	*cStanIOwy &= ~MIO10;	break;
		case ADR_MOD2:	*cStanIOwy &= ~MIO20;	break;
		case ADR_MOD3:	*cStanIOwy &= ~MIO30;	break;
		case ADR_MOD4:	*cStanIOwy &= ~MIO40;	break;
		}
	}
	cLicznikOkresuPWMTermostatu++;
}

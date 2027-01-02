//////////////////////////////////////////////////////////////////////////////
//
// Moduł obsługi sterownika ekranu dotykowego na układzie ADS7846 lub XPT2046
//
// (c) PitLab 2024
// http://www.pitlab.pl
//////////////////////////////////////////////////////////////////////////////
#include <Czas.h>
#include <Dotyk.h>
#include <LCD/ILI9488.h>
#include <LCD/RPi35B_480x320.h>
#include <Napisy.h>
#include <Rysuj.h>
#include "ModulySPI.h"
#include "KodyBledow.h"
#include "LCD.h"
#include "Ekran.h"
#include "SysDefCM7.h"
#include <stdio.h>
#include <string.h>
#include "FlashKonfig.h"
#include "semafory.h"
#include "cmsis_os2.h"

//deklaracje zmiennych
extern SPI_HandleTypeDef hspi5;
uint8_t cEtapKalibr = 0;	//etap kalibracji kolejnego punktu
stStatusDotyku_t stStatusDotyku;
stKalibracjaDotyku_t stKalibDotyku;
uint16_t sXd[PKT_KAL];	//surowy pomiar panelu rezystancyjnego dla danego punktu kalibracyjnego X
uint16_t sYd[PKT_KAL];	//surowy pomiar panelu rezystancyjnego dla danego punktu kalibracyjnego Y
uint16_t sXe[PKT_KAL];	//współrzędne ekranowe dla danego punktu kalibracyjnego X
uint16_t sYe[PKT_KAL];	//współrzędne ekranowe dla danego punktu kalibracyjnego Z
uint8_t cLicznikDotkniec;
uint8_t cLicznikPrzerwyPoDotyku;	//po naciśnięciu ekranu następuje przerwa w odczycie, po to aby w wielopoziomowym menu nie było fałszywych uruchomień
//deklaracje zmiennych
extern uint8_t cMidFont[];
extern char cNapis[50];
extern const char *cNapisLcd[];



////////////////////////////////////////////////////////////////////////////////
// Czyta dane ze sterownika ekranu dotykowego
// Parametry: chChannel - kod kanału X, Y, Z1, Z2
// Zwraca: wartość rezystancji
////////////////////////////////////////////////////////////////////////////////
uint16_t CzytajKanalDotyku(uint8_t  cKanal)
{
	uint8_t cKonfig, cDane[2];
	uint16_t sDotyk;

	cKonfig = (3<<0)|	//PD1-PD0 Power-Down Mode Select Bits: 0=Power-Down Between Conversions, 1=Reference is off and ADC is on, 2=Reference is on and ADC is off, 3=Device is always powered.
			   (0<<2)|	//SER/DFR 1=Single-Ended 0=Differential Reference Select Bit
			   (0<<3)|	//MODE 12-Bit/8-Bit Conversion Select Bit. This bit controls the number of bits for the next conversion: 0=12-bits, 1=8-bits
			   (cKanal<<4)|	//A2-A0 Channel Select Bits
			   (1<<7);	//S Start Bit.

	UstawDekoderZewn(CS_TP);							//TP_CS=0
	HAL_SPI_Transmit(&hspi5, &cKonfig, 1, HAL_DELAY_SPI);
	HAL_SPI_Receive(&hspi5, cDane, 2, HAL_DELAY_SPI);
	UstawDekoderZewn(CS_NIC);							//TP_CS=1

	//złóż liczbę 12-bitową i wyrównaj do lewej
	sDotyk = cDane[0];
	sDotyk <<= 8;
	sDotyk |= cDane[1];
	sDotyk >>= 3;
	return sDotyk;
}



////////////////////////////////////////////////////////////////////////////////
// Wyłacza ADC: DP0 = 0, powodując że aktywowane zostaje wyjście przerwaniowe TP_INT
// Parametry: brak
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
void WylaczADCDotyku(void)
{
	uint8_t cKonfig;

	cKonfig = (0<<0)|	//PD1-PD0 Power-Down Mode Select Bits: 0=Power-Down Between Conversions, 1=Reference is off and ADC is on, 2=Reference is on and ADC is off, 3=Device is always powered.
			   (0<<2)|	//SER/DFR 1=Single-Ended 0=Differential Reference Select Bit
			   (0<<3)|	//MODE 12-Bit/8-Bit Conversion Select Bit. This bit controls the number of bits for the next conversion: 0=12-bits, 1=8-bits
			   (1<<4)|	//A2-A0 Channel Select Bits
			   (1<<7);	//S Start Bit.

	UstawDekoderZewn(CS_TP);							//TP_CS=0
	HAL_SPI_Transmit(&hspi5, &cKonfig, 1, HAL_DELAY_SPI);
	UstawDekoderZewn(CS_NIC);							//TP_CS=1
}



////////////////////////////////////////////////////////////////////////////////
// Czytaj komplet danych ze sterownika ekranu dotykowego
// Parametry: nic
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
uint8_t CzytajDotyk(void)
{
	uint32_t nStanSemaforaSPI;
	uint32_t nZastanaKonfiguracja_SPI_CFG1;

	//użyj sprzętowego semafora HSEM_SPI5 do określenia dostępu do SPI5
	nStanSemaforaSPI = HAL_HSEM_IsSemTaken(HSEM_SPI5);
	if (nStanSemaforaSPI)
		return BLAD_SEMAFOR_ZAJETY;
	else
	{
		if (HAL_HSEM_Take(HSEM_SPI5, HSEM_DOTYK) == BLAD_OK)
		{
			//Ponieważ zegar SPI = 38,46 MHz a układ ADC panelu dotykowego  może pracować z prędkością max 2,5MHz a jest na tej samej magistrali co TFT,
			//więc przy każdym dostępie do extendera przestaw dzielnik zegara z 2 na 16 => 2,4 MHz
			nZastanaKonfiguracja_SPI_CFG1 = hspi5.Instance->CFG1;	//zachowaj nastawy konfiguracji SPI
			hspi5.Instance->CFG1 &= ~SPI_BAUDRATEPRESCALER_256;	//maska preskalera
			hspi5.Instance->CFG1 |= SPI_BAUDRATEPRESCALER_16;	//Bits 30:28 MBR[2:0]: master baud rate: 011: SPI master clock/16

			//domyslnie używam innej orientacji, więc zaimeń osie X i Y
			stStatusDotyku.sAdc[0] = CzytajKanalDotyku(TPCHY);	//najlepiej się zmienia dla osi X.
#ifdef LCD_ILI9488 			//wyświetlacz z Aliexpress ma odwrócony kierunek w osi Y
			stStatusDotyku.sAdc[1] = CzytajKanalDotyku(TPCHX);	//najlepiej się zmienia dla osi Y
#else
			stStatusDotyku.sAdc[1] = 4096 - CzytajKanalDotyku(TPCHX);	//Ponieważ wartość maleje dla większych Y, więc używam odwrotności
#endif
			stStatusDotyku.sAdc[2] = CzytajKanalDotyku(TPCHZ1);
			stStatusDotyku.sAdc[3] = CzytajKanalDotyku(TPCHZ2);
			WylaczADCDotyku();										//włącz reakcję na przerwanie TP_IRQ
			hspi5.Instance->CFG1 = nZastanaKonfiguracja_SPI_CFG1;	//przywróc poprzednie nastawy
			HAL_HSEM_Release(HSEM_SPI5, HSEM_DOTYK);
		}
	}

	if (stStatusDotyku.sAdc[2] > MIN_Z)	//czy siła nacisku jest wystarczająca
	{
		if (stStatusDotyku.sAdc[2] == 0x1FFF) //czy jest to brak sterownika dotyku
			return BLAD_BRAK_WYSWIETLACZA;

		stStatusDotyku.cFlagi |= DOTYK_DOTKNIETO;
		if (stStatusDotyku.cFlagi & DOTYK_SKALIBROWANY)
		{
			//oblicz współrzędne ekranowe
			float fTemp;
			fTemp = stKalibDotyku.fAx * stStatusDotyku.sAdc[0] + stKalibDotyku.fBx * stStatusDotyku.sAdc[1] + stKalibDotyku.fDeltaX;
			stStatusDotyku.sX = (uint16_t)(fTemp + 0.5f);	//uwzględnij zaokrąglenie
			fTemp = stKalibDotyku.fAy * stStatusDotyku.sAdc[0] + stKalibDotyku.fBy * stStatusDotyku.sAdc[1] + stKalibDotyku.fDeltaY;
			stStatusDotyku.sY = (uint16_t)(fTemp + 0.5f);

			//po nadpisaniu danych zdarzało się że wyliczane współrzędne wynosiły (0,0). W takiej sytuacji wymuś ponowną kalibrację
			if ((stStatusDotyku.sX == 0) && (stStatusDotyku.sY == 0))
				stStatusDotyku.cFlagi &= ~DOTYK_SKALIBROWANY;
		}
	}
	else
		stStatusDotyku.cFlagi |= DOTYK_ZWOLNONO;
	return BLAD_OK;
}



////////////////////////////////////////////////////////////////////////////////
// Kalibruje ekran rezystancyjny. Wyświetla punkty do naciśnięcia i zbiera pomiary z układu dotykowego
// Parametry: nic
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t KalibrujDotyk(void)
{
	uint8_t cBłąd = BLAD_OK;	//domyślny kod błedu;
	uint16_t sKolor;

	switch(cEtapKalibr)
	{
	case 0:	//inicjalizacja zmiennych
		RysujProstokatWypelniony(0, 0,  DISP_X_SIZE,  DISP_Y_SIZE,  CZARNY);
		setColor(BIALY);
		UstawCzcionke(cMidFont);
		RysujNapis((char*)cNapisLcd[STR_DOTKNIJ_ABY_SKALIBROWAC], CENTER, 70);
		stStatusDotyku.cFlagi = 0;
		cEtapKalibr++;
		break;

	case 1:	//wyświetl krzyżyk w prawym górnym rogu
		sXe[0] = DISP_X_SIZE - BRZEG;
		sYe[0] = BRZEG;
		break;

	case 2:	//wyświetl krzyżyk w lewym górnym rogu
		sXe[1] = BRZEG;
		sYe[1] = BRZEG;
		break;

	case 3:	//wyświetl krzyżyk w lewym dolnym rogu
		sXe[2] = BRZEG;
		sYe[2] = DISP_Y_SIZE - BRZEG;
		break;
	}

	//czekaj na naciśnięcie
	if (stStatusDotyku.sAdc[2] > MIN_Z)		//czy siła nacisku jest wystarczająca
	{
		//if ((statusDotyku.cFlagi & DOTYK_DOTKNIETO) && (!(statusDotyku.cFlagi & DOTYK_ZAPISANO)))
		if (stStatusDotyku.cFlagi & DOTYK_DOTKNIETO)
		{
			sXd[cEtapKalibr-1] = stStatusDotyku.sAdc[0];
			sYd[cEtapKalibr-1] = stStatusDotyku.sAdc[1];
			setColor(CZARNY);	//ustaw czarny kolor aby zamazać stary krzyżyk
			stStatusDotyku.sAdc[2] = 0;
		}
	}
	else	//ekran nie dotknięty
	{
		if (stStatusDotyku.cFlagi & DOTYK_DOTKNIETO)		//jeżeli był dotknięty
		{
			setColor(BIALY);	//ponownie rysuj krzyzyk na biało
			cEtapKalibr++;
			if (cEtapKalibr == PKT_KAL+1)
			{
				ObliczKalibracjeDotyku3Punktowa();		//OK
				//ObliczKalibracjeDotykuWielopunktowa();	//Źle
				stStatusDotyku.cFlagi |= DOTYK_SKALIBROWANY;

				uint8_t chDane[ROZMIAR_PACZKI_KONFIGU-2];

				for (uint8_t n=0; n<ROZMIAR_PACZKI_KONFIGU-2; n++)
					chDane[n] = 0;

				KonwFloat2Char(stKalibDotyku.fAx, &chDane[0]);
				KonwFloat2Char(stKalibDotyku.fAy, &chDane[4]);
				KonwFloat2Char(stKalibDotyku.fDeltaX, &chDane[8]);

				KonwFloat2Char(stKalibDotyku.fBx, &chDane[12]);
				KonwFloat2Char(stKalibDotyku.fBy, &chDane[16]);
				KonwFloat2Char(stKalibDotyku.fDeltaY, &chDane[20]);
				cBłąd = ZapiszPaczkeKonfigu(FKON_KALIBRACJA_DOTYKU, chDane);
				if (cBłąd == BLAD_OK)
					stStatusDotyku.cFlagi |= DOTYK_ZAPISANO;
				cEtapKalibr = 0;
				RysujProstokatWypelniony(0, 0,  DISP_X_SIZE,  DISP_Y_SIZE,  CZARNY);
				return BLAD_GOTOWE;	//kod wyjścia z procedury kalibracji
			}
			stStatusDotyku.cFlagi &= ~DOTYK_DOTKNIETO;
		}
	}

	//rysuj krzyżyk kalibracyjny dla etapów większych niż 0
	if (cEtapKalibr)
	{
		RysujLiniePozioma(sXe[cEtapKalibr-1] - KRZYZ/2, sYe[cEtapKalibr-1], KRZYZ);
		RysujLiniePionowa(sXe[cEtapKalibr-1], sYe[cEtapKalibr-1] - KRZYZ/2, KRZYZ);
	}

	cBłąd = CzytajDotyk();
	sKolor = getColor();	//zapamiętaj kolor
	setColor(ZOLTY);
	sprintf(cNapis, "Dotyk ADC:");
	RysujNapis(cNapis, 80, 140);
	sprintf(cNapis, "X = %d   ", stStatusDotyku.sAdc[0]);
	RysujNapis(cNapis, 80, 160);
	sprintf(cNapis, "Y = %d   ", stStatusDotyku.sAdc[1]);
	RysujNapis(cNapis, 80, 180);
	sprintf(cNapis, "Z = %d   ", stStatusDotyku.sAdc[2]);
	RysujNapis(cNapis, 80, 200);
	setColor(sKolor);	//przywróć kolor

	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Kalibracja ekranu dotykowego na podstawie dokumentu: Calibration in touch-screen systems https://www.ti.com/lit/pdf/slyt277
// Xe1, Xe2, Xe3 oraz Ye1, Ye2, Ye3 - współrzędne X i Y punktów kalibracyjnych wyświetlanych na ekranie
// Xd1, Xd2, Xd3 oraz Yd1, Yd2, Yd3 - wartości X i Y odczytane z panelu dotykowego
// ax, ay, bx, by - wspólczynniki kalibracyjne równania uwzględniającego skalowania i rotację
// deltaX, deltaY - przesunięcie między punktami
//     |Xd1  Yd1  1|
// A = |Xd2  Yd2  1|  macierz A
//     |Xd3  Yd3  1|
//
// |Xe1|       |ax    |
// |Xe2| = A x |bx    |
// |Xe3|       |deltaX|
//
// |Ye1|       |ay    |
// |Ye2| = A x |by    |
// |Ye3|       |deltaY|
//
// n - liczba punktów kalibracji
// Parametry: nic
// Zwraca: nic
/////////////////////////
void ObliczKalibracjeDotykuWielopunktowa(void)
{
	uint8_t n;
	uint32_t nX1, nX2, nX3;
	uint32_t nY1, nY2, nY3;
	uint32_t a, b, c, d, e;
	float fDeltaX1, fDeltaX2, fDeltaX3;
	float fDeltaY1, fDeltaY2, fDeltaY3;
	float fWyznacznik;

	// X1 = suma od k=1 do n Xd[k] * Xe[k]
	// X2 = suma od k=1 do n Yd[k] * Xe[k]
	// X3 = suma od k=1 do n Xe[k]
	// Y1 = suma od k=1 do n Xd[k] * Ye[k]
	// Y2 = suma od k=1 do n Yd[k] * Ye[k]
	// Y3 = suma od k=1 do n Ye[k]
	nX1 =  nX2 = nX3 = nY1 = nY2 = nY3 = 0;
	for (n=0; n<PKT_KAL; n++)
	{
		nX1 += sXd[n] * sXe[n];
		nX2 += sYd[n] * sXe[n];
		nX3 += sXe[n];
		nY1 += sXd[n] * sYe[n];
		nY2 += sYd[n] * sYe[n];
		nY3 += sYe[n];
	}

	// a = suma od k=1 do n Xd[k]^2
	// b = suma od k=1 do n Yd[k]^2
	// c = suma od k=1 do n Xd[k] * Yd[k]
	// d = suma od k=1 do n Xd[k]
	// e = suma od k=1 do n Yd[k]
	a = b = c = d = e = 0;
	for (n=0; n<PKT_KAL; n++)
	{
		a += sXd[n] * sXd[n];
		b += sYd[n] * sYd[n];
		c += sXd[n] * sYd[n];
		d += sXd[n];
		e += sYd[n];
	}

	// deltaX1 = n * (X1 * b - X2 * c) + e * (X2 * d - X1 * e) + X3 * (c * e - b * d)
	fDeltaX1 = PKT_KAL * (nX1 * b - nX2 * c) + e * (nX2 * d - nX1 * e) + nX3 * (c * e - b * d);

	// deltaX2 = n * (X2 * a - X1 * c) + d * (X1 * e - X2 * d) + X3 * (c * d - a * e)
	fDeltaX2 = PKT_KAL * (nX2 * a - nX1 * c) + d * (nX1 * e - nX2 * d) + nX3 * (c * d + a * e);

	// deltaX3 = X3 * (a * b - c^2) + X1 * (c * e - b * d) + X2 * (c * d - a * e)
	fDeltaX3 = nX3 * (a * b - c * c) + nX1 + (c * e - b * d) + nX2 * (c * d - a * e);

	// deltaY1 = n * (Y1 * b - Y2 * c) + e * (Y2 * d - Y1 * e) + Y3 * (c * e - b * d)
	fDeltaY1 = PKT_KAL * (nY1 * b - nY2 * c) + e * (nY2 * d - nY1 * e) + nY3 + (c * e - b * d);

	// deltaY2 = n * (Y2 * a - Y1 * c) + d * (Y1 * e - Y2 * d) + Y3 * (c * d - a * e)
	fDeltaY2 = PKT_KAL * (nY2 * a - nY1 * c) + d * (nY1 * e - nY2 * d) + nY3 * (c * d - a * e);

	// deltaY3 = Y3 * (a * b - c^2) + Y1 * (c * e - b * d) + Y2 * (c * d - a * e)
	fDeltaY3 = nY3 * (a * b * c * c) + nY1 + (c * e - b * d) + nY2 * (c * d - a * e);

	// delta = n * (a * b - c^2) + 2 * c * d * e - a * e^2 - b * d^2  (wyznacznik macierzy A)
	fWyznacznik =  PKT_KAL * (a * b - c * c) + 2 * c * d * e - a * e * e - b * d * d;

	//oblicz finalne współczynniki kalibracji
	stKalibDotyku.fAx = fDeltaX1 / fWyznacznik;		// ax = deltaX1 / delta
	stKalibDotyku.fBx = fDeltaX2 / fWyznacznik;		// bx = deltaX2 / delta
	stKalibDotyku.fDeltaX = fDeltaX3 / fWyznacznik;	// deltaX = deltaX3 / delta
	stKalibDotyku.fAy = fDeltaY1 / fWyznacznik;		// ay = deltaY1 / delta
	stKalibDotyku.fBy = fDeltaY2 / fWyznacznik;		// by = deltaY2 / delta
	stKalibDotyku.fDeltaY = fDeltaY3 / fWyznacznik;	// deltaY = deltaY3 / delta
}



////////////////////////////////////////////////////////////////////////////////
// Kalibracja ekranu dotykowego na podstawie dokumentu: Calibration in touch-screen systems https://www.ti.com/lit/pdf/slyt277
// kalibracja dla tylko 3 punktów. Przetestowana, działa poprawnie
// Genialny kalkulator macierzy do testów: https://matrixcalc.org/pl/#%7B%7B678,2169,1%7D,%7B2807,1327,1%7D,%7B2629,3367,1%7D%7D%5E%28-1%29
void ObliczKalibracjeDotyku3Punktowa(void)
{
	float fWyznacznik;
	int32_t a11, a12, a13, a21, a22, a23, a31, a32, a33;
	//     |Xd1  Yd1  1|
	// A = |Xd2  Yd2  1|  macierz A
	//     |Xd3  Yd3  1|
	//
	// gdzie A^-1 oznacza macierz odwrotną

	//Aby ją wyznaczyć najpierw liczę wyznacznik macierzy metodą Sarrusa (https://www.naukowiec.org/wzory/matematyka/wyznacznik-macierzy-3x3--metoda-sarrusa_618.html):
	//          |a11  a12  a13|
	// det(A) = |a21  a22  a23|  = a11 a22 a33 + a12 a23 a31 + a13 a21 a32 − (a13 a22 a31 + a11 a23 a32 + a12 a21 a33)
	//          |a31  a32  a33|
	//
	fWyznacznik = sXd[0] * sYd[1] * 1 + sYd[0] * 1 * sXd[2] + 1 * sXd[1] * sYd[2] - (1 * sYd[1] * sXd[2] + sXd[0] * 1 * sYd[2] + sYd[0] * sXd[1] * 1);	//OK

	//Aby wyznaczyć macierz odwrotną korzystam z metody dopełnień algebraicznych: https://www.naukowiec.org/wiedza/matematyka/macierz-odwrotna_607.html
	a11 = sYd[1] - sYd[2];							// a11 = +1 *(a22 * a33 - a23 * a32)
	a12 = -1 * (sXd[1] - sXd[2]);					// a12 = -1 * (a21 * a33 - a23 * a31)
	a13 = sXd[1] * sYd[2] - sYd[1] * sXd[2];		// a13 = +1 * (a21 * a32 - a22 * a31)
	a21 = -1 * (sYd[0] - sYd[2]);					// a21 = -1 * (a12 * a33 - a13 * a32)
	a22 = sXd[0] - sXd[2];							// a22 = +1 * (a11 * a33 - a13 * a31)
	a23 = -1 * (sXd[0] * sYd[2] - sYd[0] * sXd[2]);	// a23 = -1 * (a11 * a32 - a12 * a31)	- tutaj jest błąd na naukowiec.org
	a31 = sYd[0] - sYd[1];							// a31 = +1 * (a12 * a23 - a13 * a22)
	a32 = -1 * (sXd[0] - sXd[1]);					// a32 = -1 * (a11 * a23 - a13 * a21)
	a33 = sXd[0] * sYd[1] - sYd[0] * sXd[1];		// a33 = +1 * (a11 * a22 - a12 * a21)

	//teraz trzeba transponować macierz, czyli zamienić wiersze z kolumnami, ma to wygladać tak
	//       |a11 a21 a31|
	// A^T = |a12 a22 a32|
	//       |a13 a23 a33|

	//Finalnym krokiem uzyskania macierzy odwrotnej jest podzielenie transponowanej macierzy odwrotnej przez wyznacznik a nastepnie pomnożenie przez wektor współrzędnych ekranowych
	// |ax|              |sXe1|
	// |bx|     = A^-1 x |sXe2|
	// |deltaX|          |sXe3|
	//
	// |ay|              |sYe1|
	// |by|     = A^-1 x |sYe2|
	// |deltay|          |sYe3|

	stKalibDotyku.fAx = (a11 * sXe[0] + a21 * sXe[1] + a31 * sXe[2]) / fWyznacznik;
	stKalibDotyku.fBx = (a12 * sXe[0] + a22 * sXe[1] + a32 * sXe[2]) / fWyznacznik;
	stKalibDotyku.fDeltaX = (a13 * sXe[0] + a23 * sXe[1] + a33 * sXe[2]) / fWyznacznik;

	stKalibDotyku.fAy = (a11 * sYe[0] + a21 * sYe[1] + a31 * sYe[2]) / fWyznacznik;
	stKalibDotyku.fBy = (a12 * sYe[0] + a22 * sYe[1] + a32 * sYe[2]) / fWyznacznik;
	stKalibDotyku.fDeltaY = (a13 * sYe[0] + a23 * sYe[1] + a33 * sYe[2]) / fWyznacznik;
}



////////////////////////////////////////////////////////////////////////////////
// Przykład obliczeń z 3 strony dokumentu slyt277.pdf
// Parametry: nic
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
void TestObliczenKalibracji(void)
{
	sXe[0] = 64;
	sYe[0] = 384;
	sXd[0] = 678;
	sYd[0] = 2169;

	sXe[1] = 192;
	sYe[1] = 192;
	sXd[1] = 2807;
	sYd[1] = 1327;

	sXe[2] = 192;
	sYe[2] = 576;
	sXd[2] = 2629;
	sYd[2] = 3367;

	ObliczKalibracjeDotyku3Punktowa();

	assert(stKalibDotyku.fAx > 0.06226);
	assert(stKalibDotyku.fAx < 0.06228);
	assert(stKalibDotyku.fBx > 0.0054333);
	assert(stKalibDotyku.fBx < 0.0054335);
	assert(stKalibDotyku.fDeltaX > 9.9950);
	assert(stKalibDotyku.fDeltaX < 9.9952);
	assert(stKalibDotyku.fAy > -0.016301);
	assert(stKalibDotyku.fAy < -0.016299);
	assert(stKalibDotyku.fBy > 0.18680);
	assert(stKalibDotyku.fBy < 0.18682);
	assert(stKalibDotyku.fDeltaY > -10.14578);
	assert(stKalibDotyku.fDeltaY < -10.14576);
}



////////////////////////////////////////////////////////////////////////////////
// Wykonuje test panelu dotykowego wymagajac naciśniecia ekranu 6 razy
// Parametry: nic
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t TestDotyku(void)
{
	extern uint8_t cRysujRaz;
	uint8_t cBłąd;
	uint16_t sKolor = getColor();	//zapamiętaj kolor
	static uint8_t cLicznikPalety;

	if (cRysujRaz)
	{
		cRysujRaz = 0;
		setColor(SZARY40);
		sprintf(cNapis, "Test kalibracji");
		RysujNapis(cNapis, CENTER, 60);
		setColor(SZARY50);
		sprintf(cNapis, "Nacisnij ekran 6 razy aby zakonczyc");
		RysujNapis(cNapis, CENTER, 80);
	}

	if (stStatusDotyku.cFlagi & DOTYK_DOTKNIETO)		//jeżeli był dotknięty
	{
		setColor(BIALY);
		RysujLiniePozioma(stStatusDotyku.sX - KRZYZ/2, stStatusDotyku.sY, KRZYZ);
		RysujLiniePionowa(stStatusDotyku.sX, stStatusDotyku.sY - KRZYZ/2, KRZYZ);

		setColor(ZOLTY);
		sprintf(cNapis, "Dotyk @ (%d, %d) = %d ", stStatusDotyku.sX, stStatusDotyku.sY, stStatusDotyku.sAdc[2]);
		RysujNapis(cNapis, 80, 140);

		setColor(sKolor);	//przywróć kolor
		stStatusDotyku.cFlagi &= ~DOTYK_DOTKNIETO;
		if (cLicznikDotkniec++ == 6)		//gdy licznik dotknięć doliczy do zadanej wartosci wtedy zakończ test
		{
			RysujProstokatWypelniony(0, 0,  DISP_X_SIZE,  DISP_Y_SIZE,  CZARNY);
			cLicznikDotkniec = 0;
			return BLAD_GOTOWE;
		}
	}

	cBłąd = CzytajDotyk();
	cLicznikPalety++;
	cLicznikPalety &= 1;
	switch (cLicznikPalety)
	{
	case 0: setColor(ZOLTY);	break;
	case 1:	setColor(ZIELONY);	break;
	}
	sprintf(cNapis, "Pomiar: %d, %d, %d   ", stStatusDotyku.sAdc[0], stStatusDotyku.sAdc[1], stStatusDotyku.sAdc[2]);
	RysujNapis(cNapis, 80, 160);
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Odczytaj współczynniki kalibracji ekranu z EEPROM
// Parametry: nic
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t InicjujDotyk(void)
{
	uint8_t n, cPaczka[ROZMIAR_PACZKI_KONFIGU];
	uint8_t cBłąd = BLAD_BRAK_KONFIG;
	extern uint32_t nZainicjowanoCM7;		//flagi inicjalizacji sprzętu

	for (n=0; n<4; n++)
		stStatusDotyku.sAdc[n] = 0;
	stStatusDotyku.cFlagi = 0;
	stStatusDotyku.sX = 0;
	stStatusDotyku.sY = 0;
	//stStatusDotyku.nOstCzasPomiaru = 0;

	n = CzytajPaczkeKonfigu(cPaczka, FKON_KALIBRACJA_DOTYKU);
	if (n == ROZMIAR_PACZKI_KONFIGU)
	{
		stKalibDotyku.fAx = KonwChar2Float(&cPaczka[2]);
		stKalibDotyku.fAy = KonwChar2Float(&cPaczka[6]);
		stKalibDotyku.fDeltaX = KonwChar2Float(&cPaczka[10]);
		stKalibDotyku.fBx = KonwChar2Float(&cPaczka[14]);
		stKalibDotyku.fBy = KonwChar2Float(&cPaczka[18]);
		stKalibDotyku.fDeltaY = KonwChar2Float(&cPaczka[22]);

		stStatusDotyku.cFlagi |= DOTYK_SKALIBROWANY;
		cBłąd = BLAD_OK;
	}

	//sprawdź obecność panelu dotykowego
	cBłąd = CzytajDotyk();
	if (stStatusDotyku.sAdc[0] == 0x1FFF)		//taką wartość zwraca gdy nie ma podłączonego ekranu
	{
		nZainicjowanoCM7 &= ~INIT_DOTYK;
		cBłąd = BLAD_BRAK_DANYCH;
	}
	else
		nZainicjowanoCM7 |= INIT_DOTYK;

	return cBłąd;
}



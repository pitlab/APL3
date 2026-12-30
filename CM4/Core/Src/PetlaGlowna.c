//////////////////////////////////////////////////////////////////////////////
//
// Moduł obsługi pętli głównej programu autopilota na rdzeniu CM4
//
//
// (c) PitLab 2024
// http://www.pitlab.pl
//////////////////////////////////////////////////////////////////////////////
#include "PetlaGlowna.h"
#include "Czas.h"
#include <Adc.h>
#include <DShot.h>
#include <Fram.h>
#include <GNSS.h>
#include <KonfigFram.h>
#include <Main.h>
#include <Mikser.h>
#include <Nmea.h>
#include "ModulyWew.h"
#include "WymianaCM4.h"
#include "HMC5883.h"
#include "JednostkaInercyjna.h"
#include <stdio.h>
#include <SBus.h>
#include <WS281x.h>
#include "Modul_I2P.h"
#include "MS4525.h"
#include "ND130.h"
#include "RegulatorPID.h"
#include "WeWyRC.h"
#include "KontrolerLotu.h"
#include "SampleAudio.h"
#include "Crossfire.h"
#include <Kalman.h>
#include <KalmanWysokosci10X10Z.h>
#include "BMP585.h"
#include <VL53L1.h>
#include "PL-2000.h"
#include <INA219.h>
#include <INA226.h>
#include <KalmanKalibracjiMagnetometrow12X9Z.h>
#include <KalmanKatow10X9Z.h>
#include "BenewakeI2C.h"
#include "Uarty.h"
#include <KalibracjaMagMetodaElipsoidy.h>

extern unia_wymianyCM4_t uDaneCM4;
extern unia_wymianyCM7_t uDaneCM7;
uint16_t sGenerator;
uint32_t nCzasOstatniegoOdcinka;	//przechowuje czas uruchomienia ostatniego odcinka
uint32_t nCzasPoprzedniegoObiegu;	//czas [us] poprzedniego obiegu pętli głównej
uint32_t ndT;						//czas [us] jaki upłynął od poprzeniego obiegu pętli
uint32_t nCzasBiezacy;
uint8_t cNrOdcinkaCzasu;
uint32_t nCzasOdcinka[LICZBA_ODCINKOW_CZASU];		//zmierzony czas obsługi odcinka.
uint32_t nMaxCzasOdcinka[LICZBA_ODCINKOW_CZASU];	//maksymalna wartość czasu odcinka
uint8_t cIndeksBuforaBłędów, cIndeksKasowaniaBłędów;
uint16_t sLicznikKasowaniaBłędów;
uint8_t cStanIOwy, cStanIOwe;	//stan wejść IO modułów wewnetrznych
extern uint8_t cBuforAnalizyGNSS[ROZMIAR_BUF_ANA_GNSS];
static uint8_t cEtapOperacjiZewnI2C, cEtapOperacjiWewnI2C;
uint8_t cGeneratorNapisow, cLicznikKomunikatow;
extern I2C_HandleTypeDef hi2c3;
volatile uint16_t sCzujnikOdczytywanyNaI2CExt;	//identyfikator czujnika obsługiwanego na zewntrznej magistrali I2C. Potrzebny do tego aby powiązać odczytane dane z rodzajem obróbki
volatile uint16_t sCzujnikZapisywanyNaI2CExt;	//identyfikator czujnika obsługiwanego na zewntrznej magistrali I2C. Potrzebny do tego aby powiązać odczytane dane z rodzajem obróbki
volatile uint16_t sCzujnikOdczytywanyNaI2CInt;	//identyfikator czujnika obsługiwanego na wewnętrznej magistrali I2C: MAG_MMC lub MAG_IIS
volatile uint16_t sCzujnikZapisywanyNaI2CInt;
uint16_t sNoweDaneI2C;	//zestaw flag informujący o pojawieniu sie nowych danych odebranych na magistrali I2C
extern uint16_t sLicznikCzasuKalibracji;
uint8_t cPoprzedniRodzajPomiaru;	//okresla czy poprzedni pomiar magnetometrem MMC był ze zmianą przemagnesowania czy bez
float fPoleCzujnkaMMC[3];
//extern stRC2_t stRC;		//struktura przechowująca dane odbiorników RC
extern stRC_t stRC1, stRC2;	//struktura danych odbiorników RC1 i RC2
extern stKonfPID_t stKonfigPID[LICZBA_PID];	//struktura przechowująca dane dotyczące konfiguracji regulatora PID
extern stMikser_t stMikser[KANALY_MIKSERA];	//struktura zmiennych miksera
extern float fSkalaWartosciZadanejAkro[LICZBA_DRAZKOW];	//wartość zadana dla pełnego wychylenia drążka aparatury w trybie AKRO
extern float fSkalaWartosciZadanejStab[LICZBA_DRAZKOW];	//wartość zadana dla pełnego wychylenia drążka aparatury w trybie STAB
extern uint16_t sWysterowanieMin;		//wartość wysterowania regulatorów dla uzyskania obrotów minimalnych w trakcie lotu
extern uint16_t sWysterowanieZawisu;	//wartość wysterowania regulatorów dla uzyskania obrotów pozwalajacych na zawis
extern uint16_t sWysterowanieMax;		//wartość wysterowania regulatorów dla uzyskania obrotów maksymalnych
extern uint8_t cTrybRegulacji[LICZBA_REG_PARAM];	//rodzaj regulacji dla 4 podstawowych parametrów sterowanych z aparatury
extern uint8_t cFunkcjaWyjscRC[KANALY_WYJSC_RC];		//funkcje przypisane do kanałów wyjściowych: silnik, LED, retransmisja wejścia RC
extern uint8_t cFunkcjaSilnika[KANALY_MIKSERA];		//funkcje przypisane do silników: normalna praca lub analiza FFT rezonansu drgań ramy
extern uint16_t sTS_CAL1, sTS_CAL2;	//wspólczynniki kalibracji czujnika temperatury odczytywane w CM7 i przekazywane poleceniem
extern uint8_t cWykonanoPomiarADC;	//pole bitowe wykonania pomiarów bit0 = ADC2, bit1 = ADC3
uint8_t cBityPozwoleniaNaPomiarADC;	//pole bitowe informujące który pomiar można wykonać w danym obiegu pętli
extern uint16_t sWysterowanieIdentSiln;	//wysterowanie silników podczas procesu identfikacji
uint8_t cTrwaTransmisjaI2C;
uint8_t cTimeoutObsługiZewI2C, cTimeoutObsługiWewI2C;	//liczniki timeoutu trwania obsługi I2C
extern float fPrzesMagn1[3], fSkaloMagn1[3];
extern float fPrzesMagn2[3], fSkaloMagn2[3];
extern float fPrzesMagn3[3], fSkaloMagn3[3];
extern stKorekcjaMag_t stKorekcjaMag1, stKorekcjaMag2, stKorekcjaMag3;


////////////////////////////////////////////////////////////////////////////////
// Pętla główna programu autopilota
// Parametry: brak
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
void PetlaGlowna(void)
{
	uint8_t cBłąd;
	//przykłady machania pinami IO
	//HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_9);	//kanał serw 1 skonfigurowany jako IO
	//HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_10);	//kanał serw 2 skonfigurowany jako IO
	//HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_0);	//kanał serw 4 skonfigurowany jako IO
	//HAL_GPIO_TogglePin(GPIOB, GPIO_PIN_1);	//kanał serw 5 skonfigurowany jako IO
	//HAL_GPIO_TogglePin(GPIOI, GPIO_PIN_10);	//kanał serw 7 skonfigurowany jako IO

	//Ponieważ dekoder modułów  steruje zarówno linią CS modułu oraz przełącza multipleksery kanałów przetwornika A/C
	// więc równolegle z pierwszymi 8 odcinkami pętli głównej wykonaj pomiary analogowe
	if (cNrOdcinkaCzasu < LICZBA_POMIAROW_ADC3)
	{
		cBłąd = ObsługaDekoderaiADC(cNrOdcinkaCzasu, cBityPozwoleniaNaPomiarADC);	//zarządza rozpoczęciem pomiaru ADC i pobraniem wyników, przełacza dekoder modułów
		PrzechwyćBłąd(cBłąd);
	}

	switch (cNrOdcinkaCzasu)
	{
	case ADR_MOD1:		//obsługa modułu w gnieździe 1
		break;

	case 11:			//moduł jest obsługiwany na 2 slotach aby szybciej dostarczać dane dla filtrów  i FFT
	case ADR_MOD2:		//obsługa modułu w gnieździe 2
		cBłąd = ObslugaModuluI2P(ADR_MOD2, &cStanIOwy);
		PrzechwyćBłąd(cBłąd);
		break;

	case ADR_MOD3:		//obsługa modułu w gnieździe 3
		ObslugaBMP585();
		break;

	case ADR_MOD4:		//obsługa modułu w gnieździe 4
		//do; while (( chWykonanoPomiarADC != WYKONANO_POMIAR_ADC2) || (chWykonanoPomiarADC != WYKONANO_POMIAR_ADC3));	//czekaj na wykonanie pomiarów ADC
		break;

	case 4:		cBłąd = ObsługaUART8(&uDaneCM4.dane);	//obsługa GNSS lub Crossfire na UART8
		PrzechwyćBłąd(cBłąd);
		break;

	case 5:
		uDaneCM4.dane.sNowyPomiar &= ~(NP_MAG1 | NP_MAG2 | NP_MAG3 | NP_EXT_IAS);	//unieważnij poprzednie pomiary czujników I2C. Flagi nowych pomiarów zostaną ustawnine w funkcji ObslugaCzujnikowI2C()
		if (sNoweDaneI2C)
			ObslugaCzujnikowI2C(&sNoweDaneI2C);	//jeżeli odebrano nowe dane z czujników na obu magistralach I2C: wewnętrznej I2C4 i zewnętrznej I2C3, to je obrób
		cBłąd = RozdzielniaOperacjiI2C();
		PrzechwyćBłąd(cBłąd);
		break;

	case 6:	//przepisz czujniki do struktury BSP - finalnie ma to zrobić filtr Kalmana
		FiltrDanychIMUiWysokosci(&uDaneCM4.dane);

		if (uDaneCM4.dane.nZainicjowano & INIT_KALMAN_WYSOKOSCI)
		{
			cBłąd = PredykcjaFiltraKalmanaWysokości10X10Z(&uDaneCM4.dane);
			PrzechwyćBłąd(cBłąd);
			if (uDaneCM4.dane.sNowyPomiar & NP_WYS1)
				cBłąd = AktulizacjaCzujnikiemCiśnienia1FiltraKalmanaWysokości10X10Z(&uDaneCM4.dane);

			if (uDaneCM4.dane.sNowyPomiar & NP_WYS3)
				cBłąd = AktulizacjaCzujnikiemCiśnienia2FiltraKalmanaWysokości10X10Z(&uDaneCM4.dane);

			//przyspieszenia są aktualizowane w każdym obiegu pętli
			cBłąd = AktulizacjaAkcelerometrem1FiltraKalmanaWysokości10X10Z(&uDaneCM4.dane);
			cBłąd = AktulizacjaAkcelerometrem2FiltraKalmanaWysokości10X10Z(&uDaneCM4.dane);
			PrzechwyćBłąd(cBłąd);
			uDaneCM4.dane.sNowyPomiar &= ~(NP_WYS1 | NP_WYS2 | NP_WYS3);	//usuń flagę nowych pomiarów wysokości
		}
		else	//jeżeli filtr nie jest zainicjowany to inicjuj go
		{
			cBłąd = InicjujFiltrKalmanaWysokości10X10Z(&uDaneCM4.dane);
			PrzechwyćBłąd(cBłąd);
		}

		/*/testowo filtr kalmana kalibracji magnetometrów
		if (uDaneCM4.dane.nZainicjowano & INIT_KALMAN_KAL_MAGN)
		{
			cBłąd = PredykcjaFiltraKalmanaKalibracjiMagnetometrów12X9Z(&uDaneCM4.dane);
			PrzechwyćBłąd(cBłąd);
			if (uDaneCM4.dane.sNowyPomiar & NP_MAG1)
			{
				cBłąd = AktulizacjaMag1FiltraKalmanaKalibracjiMagnetometrów12X9Z(&uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
			}
			if (uDaneCM4.dane.sNowyPomiar & NP_MAG2)
			{
				cBłąd = AktulizacjaMag2FiltraKalmanaKalibracjiMagnetometrów12X9Z(&uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
			}
		}
		else
		{
			cBłąd = InicjujFiltrKalmanaKalibracjiMagnetometrów12X9Z(&uDaneCM4.dane);
			PrzechwyćBłąd(cBłąd);
		}*/
		break;

	case 7:
		nCzasBiezacy = PobierzCzasT7();
		ndT = MinalCzas2T7(nCzasPoprzedniegoObiegu, nCzasBiezacy);	//licz czas od ostatniego obiegu pętli
		uDaneCM4.dane.ndT = ndT;
		nCzasPoprzedniegoObiegu = nCzasBiezacy;
		if (uDaneCM7.dane.stSym.cFlagi & SYM_WLACZONA)
			JednostkaInercyjnaTrygonometria(uDaneCM7.dane.stSym.fPrędkośćKątowa, uDaneCM7.dane.stSym.fAkcelerometr, uDaneCM7.dane.stSym.fMagnetometr, &uDaneCM4.dane, ndT);
		else
			JednostkaInercyjnaTrygonometria(uDaneCM4.dane.fZyroKal1, uDaneCM4.dane.fAkcel1, uDaneCM4.dane.fMagne1, &uDaneCM4.dane, ndT);
		break;

	case 8:	//JednostkaInercyjnaKwaterniony(ndT, (float*)uDaneCM4.dane.fZyroKal2, (float*)uDaneCM4.dane.fAkcel2, (float*)uDaneCM4.dane.fMagne2);	break;	//dane do IMU2
		if (uDaneCM7.dane.stSym.cFlagi & SYM_WLACZONA)
			JednostkaInercyjnaKwaterniony(uDaneCM7.dane.stSym.fPrędkośćKątowa, uDaneCM7.dane.stSym.fAkcelerometr, uDaneCM7.dane.stSym.fMagnetometr, ndT);		//symulacja
		else
			JednostkaInercyjnaKwaterniony(uDaneCM4.dane.fZyroKal1, uDaneCM4.dane.fAkcel1, uDaneCM4.dane.fMagne1, ndT);		//aby lepiej porównać wszystko licz z pierwszego kompeltu czujników
		break;

	case 9:	//obsługa odbiorników RC
		cBłąd = ObsługaRamkiSBus();
		PrzechwyćBłąd(cBłąd);
		//cBłąd = ObsługaRamkiCrossfire();
		//PrzechwyćBłąd(cBłąd);
		cBłąd = DywersyfikacjaOdbiornikowRC(&stRC1, &stRC2, uDaneCM7.dane.cWyborOdbiornikaRC, &uDaneCM4.dane);	//scalenie obu kanałów w jedne dane dane odbiornika RC
		PrzechwyćBłąd(cBłąd);
		cBłąd = AnalizujSygnalRC(&uDaneCM4.dane, &uDaneCM7.dane);
		PrzechwyćBłąd(cBłąd);
		break;

	case 10:	//filtr Kalmana kątów orientacji
		if (uDaneCM4.dane.nZainicjowano & INIT_KALMAN_KATOW)
		{
			if (uDaneCM7.dane.stSym.cFlagi & SYM_WLACZONA)		//czy trwa symulacja
			{
				cBłąd = PredykcjaFiltraKalmanaKątów10X9Z(uDaneCM7.dane.stSym.fPrędkośćKątowa, uDaneCM7.dane.stSym.fPrędkośćKątowa, &uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
				cBłąd = AktulizacjaAkcelerometrem1FiltraKalmanaKątów10X9Z(uDaneCM7.dane.stSym.fAkcelerometr, &uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
				cBłąd = AktulizacjaAkcelerometrem2FiltraKalmanaKątów10X9Z(uDaneCM7.dane.stSym.fAkcelerometr, &uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
				cBłąd = AktulizacjaMagnetometrem1FiltraKalmanaKątów10X9Z(uDaneCM7.dane.stSym.fMagnetometr, &uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
				cBłąd = AktulizacjaRóżnicąŻyroFiltraKalmanaKątów10X9Z(uDaneCM7.dane.stSym.fPrędkośćKątowa, uDaneCM7.dane.stSym.fPrędkośćKątowa, &uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
			}
			else	//normalna praca
			{
				cBłąd = PredykcjaFiltraKalmanaKątów10X9Z(uDaneCM4.dane.fZyroKal1, uDaneCM4.dane.fZyroKal2, &uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
				cBłąd = AktulizacjaAkcelerometrem1FiltraKalmanaKątów10X9Z(uDaneCM4.dane.fAkcel1, &uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
				cBłąd = AktulizacjaAkcelerometrem2FiltraKalmanaKątów10X9Z(uDaneCM4.dane.fAkcel2, &uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
				cBłąd = AktulizacjaRóżnicąŻyroFiltraKalmanaKątów10X9Z(uDaneCM4.dane.fZyroKal1, uDaneCM4.dane.fZyroKal2, &uDaneCM4.dane);
				PrzechwyćBłąd(cBłąd);
				if (uDaneCM4.dane.sNowyPomiar & NP_MAG1)
				{
					cBłąd = AktulizacjaMagnetometrem1FiltraKalmanaKątów10X9Z(uDaneCM4.dane.fMagne1, &uDaneCM4.dane);
					PrzechwyćBłąd(cBłąd);
					uDaneCM4.dane.sNowyPomiar &= ~(NP_MAG1);	//usuń flagę nowych pomiarów
				}
				if (uDaneCM4.dane.sNowyPomiar & NP_MAG2)
				{
					cBłąd = AktulizacjaMagnetometrem2FiltraKalmanaKątów10X9Z(uDaneCM4.dane.fMagne2, &uDaneCM4.dane);
					PrzechwyćBłąd(cBłąd);
					uDaneCM4.dane.sNowyPomiar &= ~(NP_MAG2);	//usuń flagę nowych pomiarów
				}
				if (uDaneCM4.dane.sNowyPomiar & NP_MAG3)
				{
					cBłąd = AktulizacjaMagnetometrem3FiltraKalmanaKątów10X9Z(uDaneCM4.dane.fMagne3, &uDaneCM4.dane);
					PrzechwyćBłąd(cBłąd);
					uDaneCM4.dane.sNowyPomiar &= ~(NP_MAG3);	//usuń flagę nowych pomiarów
				}
			}
		}
		else	//jeżeli filtr nie jest zainicjowany to inicjuj go
		{
			cBłąd = InicjujFiltrKalmanaKątów10X9Z(&uDaneCM4.dane);
			PrzechwyćBłąd(cBłąd);
		}
		break;

	case 12:	//wymień dane między rdzeniami
		cBłąd = UstawDaneWymiany_CM4();
		if (cBłąd != BLAD_HAL)	//timeout HAL jest czymś normalnym przy dostępie do semafora rozdzielajacego dwa asynchroniczne procesy, wiec nie raportuj tego jako bład
			PrzechwyćBłąd(cBłąd);
		cBłąd = PobierzDaneWymiany_CM7();
		if (cBłąd != BLAD_HAL)
			PrzechwyćBłąd(cBłąd);
		break;

	case 13:
		//cBłąd |= PobierzDaneExpandera(&chStanIOwe);		//wszystkie porty ustawione na wyjściowe, nie ma co pobierać
		cBłąd = WyslijDaneExpandera(cStanIOwy);
		PrzechwyćBłąd(cBłąd);

		cBłąd = WykonajPolecenieCM7();		//wykonaj polecenie przekazane z CM7
		PrzechwyćBłąd(cBłąd);
		break;

	case 14: //cBłąd = ObslugaLidaruBenewake();
		break;

	case 15:	//pozwól na testowe uruchomienie inicjalizacji
		if (cBuforAnalizyGNSS[0] == 0xFF)
		{
			//cBłąd = InicjujMikser();
			//cBłąd = InicjujWyjsciaRC();
			//cBłąd = InicjujModulI2P();
			cBłąd = InicjujPID();
			PrzechwyćBłąd(cBłąd);
			cBuforAnalizyGNSS[0] = 0;
		}
		break;

	case 16:
		/*uDaneCM4.dane.stGnss[1].dDlugoscGeo = 52.229700 * DEG2RAD;
		uDaneCM4.dane.stGnss[1].dSzerokoscGeo = 21.012200 * DEG2RAD;
		nCzasBiezacy = PobierzCzasT7();
		ZamieńGNSSnaPL_2000d(&uDaneCM4.dane.stGnss[1], &uDaneCM4.dane.stBSP);
		ndT = MinalCzasT7(nCzasBiezacy);
		nCzasBiezacy = PobierzCzasT7();
		ZamieńGNSSnaPL_2000f(&uDaneCM4.dane.stGnss[1], &uDaneCM4.dane.stBSP);
		ndT = MinalCzasT7(nCzasBiezacy);*/
		break;

	case 17:
		cBłąd = KontrolerLotu(cTrybRegulacji, ndT, &uDaneCM4.dane, stKonfigPID);
		PrzechwyćBłąd(cBłąd);
		break;

	case 18:
		cBłąd = LiczMikser(stMikser, &uDaneCM4.dane, stKonfigPID);
		PrzechwyćBłąd(cBłąd);
		break;

	case 19:
		cBłąd = AktualizujWyjsciaRC(&uDaneCM4.dane);
		PrzechwyćBłąd(cBłąd);
		break;

	default:	break;
	}



	//pomiar czasu zajętego w każdym odcinku
	nCzasOdcinka[cNrOdcinkaCzasu] = MinalCzasT7(nCzasOstatniegoOdcinka);
	if (nCzasOdcinka[cNrOdcinkaCzasu] > nMaxCzasOdcinka[cNrOdcinkaCzasu])   //przechwyć wartość maksymalną
		nMaxCzasOdcinka[cNrOdcinkaCzasu] = nCzasOdcinka[cNrOdcinkaCzasu];
	nCzasOstatniegoOdcinka = PobierzCzasT7();

	cNrOdcinkaCzasu++;
	if (cNrOdcinkaCzasu == LICZBA_ODCINKOW_CZASU)
	{
		cNrOdcinkaCzasu = 0;
		cBityPozwoleniaNaPomiarADC <<= 1;
		if (cBityPozwoleniaNaPomiarADC == 0)
			cBityPozwoleniaNaPomiarADC = 1;
	}
}



////////////////////////////////////////////////////////////////////////////////
// Wykonuje polecenie przekazane z rdzenia CM7. Dane polecenie wykonuje się tylko jeden raz.
// Chcąc wykonać je wielokrotnie, należy zmieniać wartość uDaneCM4.dane.sAdres
// Parametry: brak
// Zwraca: nic
// Czas wykonania: 680ns (dla POL_NIC)
////////////////////////////////////////////////////////////////////////////////
uint8_t WykonajPolecenieCM7(void)
{
	uint8_t cBłąd = BLAD_OK;

	if ((uDaneCM7.dane.cWykonajPolecenie != uDaneCM4.dane.cPotwierdzenieWykonania) | (uDaneCM7.dane.sAdres != uDaneCM4.dane.sAdres))
	{
		uDaneCM4.dane.cPotwierdzenieWykonania = uDaneCM7.dane.cWykonajPolecenie;	//domyślnie odeślij to co przyszło aby potwierdzić wykonanie
		uDaneCM4.dane.sAdres = uDaneCM7.dane.sAdres;	//potwierdź wykonanie operacji na tym adresie aby można było wykonać kolejną operację
		switch(uDaneCM7.dane.cWykonajPolecenie)
		{
		case POL7_NIC:	break;		//polecenie neutralne
		case POL7_KALIBRUJ_ZYRO_ZIM:	cBłąd = RozpocznijKalibracjeZeraZyroskopu(POL7_KALIBRUJ_ZYRO_ZIM);	break;		//uruchom kalibrację żyroskopów na zimno 10°C
		case POL7_KALIBRUJ_ZYRO_POK:	cBłąd = RozpocznijKalibracjeZeraZyroskopu(POL7_KALIBRUJ_ZYRO_POK);	break;		//uruchom kalibrację żyroskopów w temperaturze pokojowej 25°C
		case POL7_KALIBRUJ_ZYRO_GOR:	cBłąd = RozpocznijKalibracjeZeraZyroskopu(POL7_KALIBRUJ_ZYRO_GOR);	break;		//uruchom kalibrację żyroskopów na gorąco 40°C

		case POL7_KALIBRUJ_ZYRO_WZMP:		//uruchom kalibrację wzmocnienia żyroskopów P
		case POL7_KALIBRUJ_ZYRO_WZMQ:		//uruchom kalibrację wzmocnienia żyroskopów Q
		case POL7_KALIBRUJ_ZYRO_WZMR:		//uruchom kalibrację wzmocnienia żyroskopów R
		case POL7_ZERUJ_CALKE_ZYRO:		cBłąd = KalibracjaWzmocnieniaZyro(uDaneCM7.dane.cWykonajPolecenie);	break;	//zeruje całkę prędkosci kątowej żyroskopów przed kalibracją wzmocnienia

		case POL7_CZYTAJ_WZM_ZYROP:	//odczytaj wzmocnienia żyroskopów P
			uDaneCM4.dane.uRozne.f32[2] = CzytajFramFloat(FAH_ZYRO1P_WZMOC);
			uDaneCM4.dane.uRozne.f32[3] = CzytajFramFloat(FAH_ZYRO2P_WZMOC);
			break;

		case POL7_CZYTAJ_WZM_ZYROQ:	//odczytaj wzmocnienia żyroskopów Q
			uDaneCM4.dane.uRozne.f32[2] = CzytajFramFloat(FAH_ZYRO1Q_WZMOC);
			uDaneCM4.dane.uRozne.f32[3] = CzytajFramFloat(FAH_ZYRO2Q_WZMOC);
			break;

		case POL7_CZYTAJ_WZM_ZYROR:	//odczytaj wzmocnienia żyroskopów R
			uDaneCM4.dane.uRozne.f32[2] = CzytajFramFloat(FAH_ZYRO1R_WZMOC);
			uDaneCM4.dane.uRozne.f32[3] = CzytajFramFloat(FAH_ZYRO2R_WZMOC);
			break;

		case POL7_KAL_ZERO_MAGN1:	ZnajdzEkstremaMagnetometru((float*)uDaneCM4.dane.fMagne1);	break;	//uruchom kalibrację zera magnetometru 1
		case POL7_KAL_ZERO_MAGN2:	ZnajdzEkstremaMagnetometru((float*)uDaneCM4.dane.fMagne2);	break;	//uruchom kalibrację zera magnetometru 2
		case POL7_KAL_ZERO_MAGN3:	ZnajdzEkstremaMagnetometru((float*)uDaneCM4.dane.fMagne3);	break;	//uruchom kalibrację zera magnetometru 3

		case POL7_ZAPISZ_KONF_MAGN1:	cBłąd = ZapiszKalibracjeMagnetometru(MAG1);	break;
		case POL7_ZAPISZ_KONF_MAGN2:	cBłąd = ZapiszKalibracjeMagnetometru(MAG2);	break;
		case POL7_ZAPISZ_KONF_MAGN3:	cBłąd = ZapiszKalibracjeMagnetometru(MAG3);	break;

		case POL7_POBIERZ_KONF_MAGN1: PobierzKalibracjeMagnetometru(MAG1);	break;
		case POL7_POBIERZ_KONF_MAGN2: PobierzKalibracjeMagnetometru(MAG2);	break;
		case POL7_POBIERZ_KONF_MAGN3: PobierzKalibracjeMagnetometru(MAG3);	break;

		case POL7_ZERUJ_EKSTREMA:
			cBłąd = ZerujEkstremaMagnetometru();
			if (cBłąd)
			{
				//uDaneCM4.dane.chOdpowiedzNaPolecenie = POL7_NIC;	//jeżeli dane nie są jeszcze wyzerowane to zwróć inną odpowiedź niż numer polecenia
				uDaneCM4.dane.cPotwierdzenieWykonania = POL7_NIC;	//jeżeli dane nie są jeszcze wyzerowane to zwróć inną odpowiedź niż numer polecenia
				//cStanIOwy &= ~MIO40;	//zaświeć czerwoną LED
				//cStanIOwy |= MIO41;	//zgaś zieloną LED
			}
			else
			{
				//cStanIOwy |= MIO40;	//zgaś czerwoną LED
				//cStanIOwy &= ~MIO41;	//zaświeć zieloną LED
			}
			break;

		case POL7_INICJUJ_USREDN:	cBłąd = KalibrujCisnienie(0, 0, 0, 0, CZAS_KALIBRACJI, 0xFF);	break;	//inicjalizacja
		case POL7_ZERUJ_LICZNIK:
			sLicznikCzasuKalibracji = 0;
			break;

		case POL7_USREDNIJ_CISN1:
			cBłąd = KalibrujCisnienie(uDaneCM4.dane.fCisnieBzw[0], uDaneCM4.dane.fCisnieBzw[1], uDaneCM4.dane.fCisnieBzw[2], uDaneCM4.dane.fTemper[TEMP_BARO1], sLicznikCzasuKalibracji, 0);
			uDaneCM4.dane.uRozne.U8[0] = cBłąd;
			if (sLicznikCzasuKalibracji <= CZAS_KALIBRACJI)
				uDaneCM4.dane.uRozne.U16[POSTEP_PROCESU_U16] = sLicznikCzasuKalibracji++;
			break;

		case POL7_USREDNIJ_CISN2:
			cBłąd = KalibrujCisnienie(uDaneCM4.dane.fCisnieBzw[0], uDaneCM4.dane.fCisnieBzw[1], uDaneCM4.dane.fCisnieBzw[2], uDaneCM4.dane.fTemper[TEMP_BARO1], sLicznikCzasuKalibracji, 1);
			uDaneCM4.dane.uRozne.U8[0] = cBłąd;
			if (sLicznikCzasuKalibracji <= CZAS_KALIBRACJI)
				uDaneCM4.dane.uRozne.U16[POSTEP_PROCESU_U16] = sLicznikCzasuKalibracji++;
			break;

		case POL7_CZYTAJ_FRAM_U8:
			if (uDaneCM7.dane.cRozmiar > ROZMIAR_ROZNE_CHAR)
				uDaneCM7.dane.cRozmiar = ROZMIAR_ROZNE_CHAR;
			CzytajBuforFRAM(uDaneCM7.dane.sAdres, uDaneCM4.dane.uRozne.U8, (uint16_t)uDaneCM7.dane.cRozmiar);
			uDaneCM4.dane.cRozmiar = uDaneCM7.dane.cRozmiar;	//odeślij skorygowany rozmiar
			break;

		case POL7_CZYTAJ_FRAM_FLOAT:			//odczytaj i wyślij zawartość FRAM spod podanego adresu
			if (uDaneCM7.dane.cRozmiar > ROZMIAR_ROZNE_FLOAT)
				uDaneCM7.dane.cRozmiar = ROZMIAR_ROZNE_FLOAT;
			for (uint16_t n=0; n<uDaneCM7.dane.cRozmiar; n++)
				uDaneCM4.dane.uRozne.f32[n] = CzytajFramFloat(uDaneCM7.dane.sAdres + n*4);
			uDaneCM4.dane.cRozmiar = uDaneCM7.dane.cRozmiar;	//odeślij skorygowany rozmiar
			break;

		case POL7_ZAPISZ_FRAM_U8:	//zapisz dane uint8_t pod podany adres
			if (uDaneCM7.dane.cRozmiar > ROZMIAR_ROZNE_CHAR)
				uDaneCM7.dane.cRozmiar = ROZMIAR_ROZNE_CHAR;
			ZapiszBuforFRAM(uDaneCM7.dane.sAdres, uDaneCM7.dane.uRozne.U8, (uint16_t)uDaneCM7.dane.cRozmiar);
			uDaneCM4.dane.cRozmiar = uDaneCM7.dane.cRozmiar;	//odeślij skorygowany rozmiar
			break;

		case POL7_ZAPISZ_FRAM_FLOAT:			//zapisz przekazane dane typu float do FRAM pod podany adres
			if (uDaneCM7.dane.cRozmiar > ROZMIAR_ROZNE_FLOAT)
				uDaneCM7.dane.cRozmiar = ROZMIAR_ROZNE_FLOAT;
			for (uint16_t n=0; n<uDaneCM7.dane.cRozmiar; n++)
				ZapiszFramFloat(uDaneCM7.dane.sAdres + n*4, uDaneCM7.dane.uRozne.f32[n]);
			uDaneCM4.dane.cRozmiar = uDaneCM7.dane.cRozmiar;	//odeślij skorygowany rozmiar
			break;

		case POL7_KASUJ_DRYFT_ZYRO:
			for (uint16_t n=0; n<3; n++)
				uDaneCM4.dane.fKątZyro1[n] = uDaneCM4.dane.fKątZyro2[n] = uDaneCM4.dane.fKątAkcel[n];
			break;

		/*case POL7_REKONFIG_SERWA_RC:
			InicjujWejsciaRC();
			InicjujWyjsciaRC();
			break;*/

		case POL7_CZYSC_BLEDY:	uDaneCM4.dane.uRozne.U8[ODPOWIEDZ_U8] = BLAD_OK;	break;	//nadpisz poprzednio zwrócony błąd
		case POL7_ZBIERAJ_EKSTREMA_RC:	RozpocznijZbieranieEkstremowWejscRC();	break;	//rozpoczyna zbieranie ekstremalnych wartości kanałów obu odbiorników RC
		case POL7_ZAPISZ_EKSTREMA_RC:	ZapiszEkstremaWejscRC();	break;	//kończy zbieranie ekstremalnych wartości kanałów obu odbiorników RC i zapisuje wyniki do FRAM

		case POL7_ZAPISZ_KONFIG_PID:
	#ifdef TESTY
			assert(uDaneCM7.dane.cRozmiar == ROZMIAR_REG_PID / sizeof(float));
	#endif
			if (uDaneCM7.dane.cRozmiar > ROZMIAR_ROZNE_FLOAT)
				uDaneCM7.dane.cRozmiar = ROZMIAR_ROZNE_FLOAT;
			uint8_t chIndeksRegulatora = (uint8_t)uDaneCM7.dane.sAdres;
			uint16_t sAdresFram = FA_USER_PID +  chIndeksRegulatora * ROZMIAR_REG_PID;

			//na początek zapisz 10 floatów i  wstaw je do pamięci
			for (uint16_t n=0; n<uDaneCM7.dane.cRozmiar; n++)
				ZapiszFramFloat(sAdresFram + n*4, uDaneCM7.dane.uRozne.f32[n]);

			stKonfigPID[chIndeksRegulatora].fWzmP = uDaneCM7.dane.uRozne.f32[0];
			stKonfigPID[chIndeksRegulatora].fWzmI = uDaneCM7.dane.uRozne.f32[1];
			stKonfigPID[chIndeksRegulatora].fWzmD = uDaneCM7.dane.uRozne.f32[2];
			stKonfigPID[chIndeksRegulatora].fOgrCalki = uDaneCM7.dane.uRozne.f32[3];
			stKonfigPID[chIndeksRegulatora].fMinWyj = uDaneCM7.dane.uRozne.f32[4];
			stKonfigPID[chIndeksRegulatora].fMaxWyj = uDaneCM7.dane.uRozne.f32[5];
			stKonfigPID[chIndeksRegulatora].fSkalaWartZadanej = uDaneCM7.dane.uRozne.f32[6];
			stKonfigPID[chIndeksRegulatora].fPrzesWartZadanej = uDaneCM7.dane.uRozne.f32[7];
			stKonfigPID[chIndeksRegulatora].fWzmWyprz = uDaneCM7.dane.uRozne.f32[8];
			//ostatni float[9] zawiera flagi i nastawy 3 filtrów
			stKonfigPID[chIndeksRegulatora].cFlagi = uDaneCM7.dane.uRozne.U8[9*4+0];
			stKonfigPID[chIndeksRegulatora].cPodstFiltraD = uDaneCM7.dane.uRozne.U8[9*4+1];
			stKonfigPID[chIndeksRegulatora].cPodstFiltraWZad = uDaneCM7.dane.uRozne.U8[9*4+2];
			stKonfigPID[chIndeksRegulatora].cPodstFiltraWWej = uDaneCM7.dane.uRozne.U8[9*4+3];
			break;

		case POL7_ZAPISZ_PWM_NAPEDU:
	#ifdef TESTY
			assert(uDaneCM7.dane.cRozmiar == LICZBA_DANYCH_NAPEDU);	//zapisz 3 słowa 16-bitowe
	#endif
			for (uint16_t n=0; n<uDaneCM7.dane.cRozmiar; n++)
				ZapiszFramU16(FAU_RC_WY_MIN + n*2, uDaneCM7.dane.uRozne.U16[n]);
			sWysterowanieMin = uDaneCM7.dane.uRozne.U16[0];
			sWysterowanieMax = uDaneCM7.dane.uRozne.U16[1];
			sWysterowanieZawisu = uDaneCM7.dane.uRozne.U16[2];
			break;

		case POL7_ZAPISZ_TRYB_REG:	//rodzaj regulacji dla 4 podstawowych parametrów sterowanych z aparatury
	#ifdef TESTY
			assert(uDaneCM7.dane.cRozmiar == LICZBA_REG_PARAM);
	#endif
			ZapiszBuforFRAM(FAU_TRYB_REG, uDaneCM7.dane.uRozne.U8, uDaneCM7.dane.cRozmiar);
			for (uint16_t n=0; n<uDaneCM7.dane.cRozmiar; n++)
				cTrybRegulacji[n] = uDaneCM7.dane.uRozne.U8[n];
			break;

		case POL7_RESETUJ_CM4:
			//uDaneCM4.dane.sAdres = uDaneCM7.dane.sAdres;		//odeślij adres jako potwierdzenie zapisu
			//SCB->AIRCR |= SCB_AIRCR_SYSRESETREQ_Msk;

		   /* __disable_irq();

			// Deinit peryferiów
			HAL_DeInit();

			// Wyłącz przerwania NVIC
			for (int i = 0; i < 8; i++)
				NVIC->ICER[i] = 0xFFFFFFFF;

			// Ustaw MSP na wartość z wektora resetu
			uint32_t reset_sp = *(uint32_t *)FLASH_BANK2_BASE;
			uint32_t reset_pc = *(uint32_t *)(FLASH_BANK2_BASE + 4);

			__set_MSP(reset_sp);

			// Skok do Reset_Handler
			((void (*)(void))reset_pc)();*/
			break;

		case POL7_PRZELADUJ_WSKAZN_LED: 	cBłąd = InicjujKoloryWS281x();	break;

		case POL7_WYSTERUJ_SILNIKI_AD:
			for (uint16_t n=0; n<KANALY_MIKSERA; n++)
			{
				if (uDaneCM7.dane.uRozne.U8[1] & (1 << n))	//czy jest ustawiony bit aktywacji silnika w teście
					cFunkcjaSilnika[n] = FSIL_AN_DRGAN;	//podmień źródło danych do silnika. Po zakonczeniu będzie potrzebne przeładowanie konfiguracji
				else
					cFunkcjaSilnika[n] = FSIL_ZATRZYMANY;	//pozostałe silniki zatrzymaj
			}
			break;

		case POL7_PRZYWROC_NAPED:		//przywróć funkcję napędu dla silników po analizie FFT rezonansu ramy
			for (uint16_t n=0; n<KANALY_MIKSERA; n++)
				cFunkcjaSilnika[n] = FSIL_NAPED;
			break;

		case POL7_PRZELADUJ_PID:	cBłąd = InicjujPID();	break;	//ponownie załaduj konfigurację PID aby odświeżyć ustawienia po zmianie konfiguracji
		case POL7_CZYTAJ_KALIBR_TEMP:
			sTS_CAL1 = uDaneCM7.dane.uRozne.U16[0];
			sTS_CAL2 = uDaneCM7.dane.uRozne.U16[1];	//współczynniki kalibracji czujnika temperatury odczytywane w CM7 i przekazywane poleceniem
			break;

		case POL7_CZYTAJ_CZAS_PETLI_GL:	//odczytuje czas wykonania fragmentów petli głównej
			assert(ROZMIAR_ROZNE_SHORT >= LICZBA_ODCINKOW_CZASU+1);	//zatrzymaj gdyby bufor Różne danych był mniejszy niż liczba odcinków
			for (uint8_t n=0; n<LICZBA_ODCINKOW_CZASU+1; n++)
				//uDaneCM4.dane.uRozne.U16[n] = nCzasOdcinka[n];	//przepisz czasy wprost
				uDaneCM4.dane.uRozne.U16[n] = (nCzasOdcinka[n] + uDaneCM4.dane.uRozne.U16[n] * 3) / 4;	//przepisz czasy z filtrowaniem
			break;

		case POL7_REKONFIG_WEJSCIA_RC:	cBłąd = InicjujWejsciaRC();	break;	//wykonuje ponowną konfigurację wejść RC po zmianie konfiguracji we FRAM
		case POL7_REKONFIG_WYJSCIA_RC:	cBłąd = InicjujWyjsciaRC();	break;	//wykonuje ponowną konfigurację wyjść RC po zmianie konfiguracji we FRAM

		case POL7_URUCHOM_INDENT_SILN:
			sWysterowanieIdentSiln = uDaneCM4.dane.uRozne.U16[0];	//wysterowanie silników podczas procesu identyfikacji
			for (uint16_t n=0; n<KANALY_MIKSERA; n++)
			{
				if (uDaneCM7.dane.sAdres & (1 << n))	//czy jest ustawiony bit aktywacji silnika
					cFunkcjaSilnika[n] = FSIL_IDENTYFIKACJA;	//podmień źródło danych do silnika. Po zakonńczeniu będzie potrzebne przeładowanie konfiguracji
				else
					cFunkcjaSilnika[n] = FSIL_ZATRZYMANY;	//pozostałe silniki zatrzymaj
			}
			break;

		//case POL7_INICJUJ_KAL_MNK:	InicjujKalibracjeMagSfera(&uDaneCM4.dane);	break;
		//case POL7_KAL_MAGN_MNK:		cBłąd = ZbierajDaneMagDoKalibracji(&uDaneCM4.dane); break; //uruchom kalibrację magnetometrów metodą najmniejszych kwadratów

		case POL7_POBIERZ_KAL_MAGN12:
#ifdef DEBUG
			assert(ROZMIAR_ROZNE_FLOAT >= 12);	//sprawdź czy damy radę zmieścić dane obu magnetometrów w strukturze uRozne.f32
#endif
			/*extern float fPrzesMagn1[3], fSkaloMagn1[3];
			extern float fPrzesMagn2[3], fSkaloMagn2[3];
			for (uint8_t n=0; n<3; n++)
			{
				cBłąd |= CzytajFramFloatZWalidacja(FAH_MAGN1_SKLADNIK_X + 4*n, &fPrzesMagn1[n], VMIN_SKLADNIK_MAGN, VMAX_SKLADNIK_MAGN, VDOM_SKLADNIK_MAGN);
				uDaneCM4.dane.uRozne.f32[n + 0] = fPrzesMagn1[n];
				cBłąd |= CzytajFramFloatZWalidacja(FAH_MAGN1_MNOZNIK_X + 4*n, &fSkaloMagn1[n], VMIN_MNOZNIK_MAGN, VMAX_MNOZNIK_MAGN, VDOM_MNOZNIK_MAGN);
				uDaneCM4.dane.uRozne.f32[n + 3] = fSkaloMagn1[n];
				cBłąd |= CzytajFramFloatZWalidacja(FAH_MAGN2_SKLADNIK_X + 4*n, &fPrzesMagn2[n], VMIN_SKLADNIK_MAGN, VMAX_SKLADNIK_MAGN, VDOM_SKLADNIK_MAGN);
				uDaneCM4.dane.uRozne.f32[n + 6] = fPrzesMagn2[n];
				cBłąd |= CzytajFramFloatZWalidacja(FAH_MAGN2_MNOZNIK_X + 4*n, &fSkaloMagn2[n], VMIN_MNOZNIK_MAGN, VMAX_MNOZNIK_MAGN, VDOM_MNOZNIK_MAGN);
				uDaneCM4.dane.uRozne.f32[n + 9] = fSkaloMagn2[n];
			}*/
			for (uint16_t n=0; n<3; n++)
			{
				uDaneCM4.dane.uRozne.f32[n+0] = stKorekcjaMag1.fPrzesunięcie[n];
				uDaneCM4.dane.uRozne.f32[n+3] = stKorekcjaMag1.fMacierzKor[n][n];
				uDaneCM4.dane.uRozne.f32[n+6] = stKorekcjaMag2.fPrzesunięcie[n];
				uDaneCM4.dane.uRozne.f32[n+9] = stKorekcjaMag2.fMacierzKor[n][n];
				//uDaneCM4.dane.uRozne.f32[2*n+0] = stKorekcjaMag3.fPrzesunięcie[n];
				//uDaneCM4.dane.uRozne.f32[2*n+1] = stKorekcjaMag3.fMacierzKor[n][n];
			}
			break;

		case POL7_KASUJ_KAL_MAGN1:	//kasuj kalibrację magnetometru 1
			for (uint8_t n=0; n<3; n++)
			{
				fPrzesMagn1[n] = 0.0f;
				fSkaloMagn1[n] = 1.0f;
				ZapiszFramFloat(FAH_MAGN1_SKLADNIK_X + 4*n, fPrzesMagn1[n]);
				ZapiszFramFloat(FAH_MAGN1_MNOZNIK_X + 4*n, fSkaloMagn1[n]);
			}
			break;

		case POL7_KASUJ_KAL_MAGN2:	//kasuj kalibrację magnetometru 2
			for (uint8_t n=0; n<3; n++)
			{
				fPrzesMagn2[n] = 0.0f;
				fSkaloMagn2[n] = 1.0f;
				ZapiszFramFloat(FAH_MAGN2_SKLADNIK_X + 4*n, fPrzesMagn2[n]);
				ZapiszFramFloat(FAH_MAGN2_MNOZNIK_X + 4*n, fSkaloMagn2[n]);
			}
			break;

		case POL7_ZERUJ_KATY_ZYRO:		//zeruje kąty całkowane z prędkosci katowych żyroskopów
			for (uint8_t n=0; n<3; n++)
			{
				uDaneCM4.dane.fKątZyro1[n] = 0.0f;
				uDaneCM4.dane.fKątZyro2[n] = 0.0f;
			}
			break;

		case POL7_POBIERZ_KAL_MAGN1:
			for (uint8_t n=0; n<3; n++)
			{
				uDaneCM4.dane.uRozne.f32[n + 0] = stKorekcjaMag1.fPrzesunięcie[n];	//Przesuniecie zera
				uDaneCM4.dane.uRozne.f32[n + 3] = stKorekcjaMag1.fMacierzKor[n][n];	//wzmocnienie - główna przekatna macierzy

			}
			uDaneCM4.dane.uRozne.f32[6] = stKorekcjaMag1.fMacierzKor[0][1];		//Soft Iron
			uDaneCM4.dane.uRozne.f32[7] = stKorekcjaMag1.fMacierzKor[0][2];
			uDaneCM4.dane.uRozne.f32[8] = stKorekcjaMag1.fMacierzKor[1][2];
			break;

		case POL7_POBIERZ_KAL_MAGN2:
			for (uint8_t n=0; n<3; n++)
			{
				uDaneCM4.dane.uRozne.f32[n + 0] = stKorekcjaMag2.fPrzesunięcie[n];	//Przesuniecie zera
				uDaneCM4.dane.uRozne.f32[n + 3] = stKorekcjaMag2.fMacierzKor[n][n];	//wzmocnienie - główna przekatna macierzy

			}
			uDaneCM4.dane.uRozne.f32[6] = stKorekcjaMag2.fMacierzKor[0][1];		//Soft Iron
			uDaneCM4.dane.uRozne.f32[7] = stKorekcjaMag2.fMacierzKor[0][2];
			uDaneCM4.dane.uRozne.f32[8] = stKorekcjaMag2.fMacierzKor[1][2];
			break;

		case POL7_POBIERZ_KAL_MAGN3:
			for (uint8_t n=0; n<3; n++)
			{
				uDaneCM4.dane.uRozne.f32[n + 0] = stKorekcjaMag3.fPrzesunięcie[n];	//Przesuniecie zera
				uDaneCM4.dane.uRozne.f32[n + 3] = stKorekcjaMag3.fMacierzKor[n][n];	//wzmocnienie - główna przekatna macierzy

			}
			uDaneCM4.dane.uRozne.f32[6] = stKorekcjaMag3.fMacierzKor[0][1];		//Soft Iron
			uDaneCM4.dane.uRozne.f32[7] = stKorekcjaMag3.fMacierzKor[0][2];
			uDaneCM4.dane.uRozne.f32[8] = stKorekcjaMag3.fMacierzKor[1][2];
			break;

		case POL7_INICJUJ_ELIPSOIDA: InicjujKalibracjeMagElipsoida(&uDaneCM4.dane);	break;
		case POL7_KAL_MAGN_ELIPSOIDA: ZbierajDaneMagDoKalibracjiElipsoida(&uDaneCM4.dane);	break;

		}	//switch
	}
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja dzieli czas magistrali na poszczególne czujniki definiujac kolejność i częstotliwość ich obsługi
// Parametry: brak
// Zwraca: kod błędu operacji I2C
////////////////////////////////////////////////////////////////////////////////
uint8_t RozdzielniaOperacjiI2C(void)
{
	uint8_t cBłąd = BLAD_NIC_DO_ROBOTY;

	//operacje na zewnętrznej magistrali I2C3
	if ((cTrwaTransmisjaI2C & I2C_ZEW) == 0)
	{
		switch(cEtapOperacjiZewnI2C)
		{
		case 0x00: 	cBłąd = ObslugaMS4525();		break;
		case 0x01:	cBłąd = ObslugaHMC5883();		break;
		case 0x02:	cBłąd = ObsługaNA219();			break;
		case 0x03:	cBłąd = ObsługaNA226();			break;
		case 0x04: 	cBłąd = ObsługaVL53L1();		break;
		case 0x05:	cBłąd = ObsługaI2C_LidaruBenewake();	break;
		default: break;
		}
		if (cBłąd == BLAD_OK)				//kod błędu BLAD_OK oznacza że transmisja I2C została rozpoczęta
		{
			cTrwaTransmisjaI2C |= I2C_ZEW;
			//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);	//Serwo 1 PB9
		}
		cEtapOperacjiZewnI2C++;
		cEtapOperacjiZewnI2C &= 0x07;
	}
	else
	{
		cTimeoutObsługiZewI2C++;
		if (cTimeoutObsługiZewI2C > TIMEOUT_SEKWENCJI_I2C)
		{
			cTimeoutObsługiZewI2C = 0;
			cTrwaTransmisjaI2C &= ~I2C_ZEW;	//po timeoucie zezwól na kolejną transmisję
		}
	}

	//operacje na wewnętrznej magistrali I2C4
	cBłąd = BLAD_NIC_DO_ROBOTY;
	if ((cTrwaTransmisjaI2C & I2C_WEW) == 0)
	{
		//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_RESET);	//Serwo 1 PB9
		switch(cEtapOperacjiWewnI2C)
		{
		case 0:	cBłąd = ObslugaIIS2MDC();		break;
		case 1:	cBłąd = ObslugaMMC3416x();		break;
		default: break;
		}
		if (cBłąd == BLAD_OK)				//kod błędu BLAD_OK oznacza że transmisja I2C została rozpoczęta
			cTrwaTransmisjaI2C |= I2C_WEW;

		cEtapOperacjiWewnI2C++;
		cEtapOperacjiWewnI2C &= 0x01;
	}
	else
	{
		cTimeoutObsługiWewI2C++;
		if (cTimeoutObsługiWewI2C > TIMEOUT_SEKWENCJI_I2C)
		{
			cTimeoutObsługiWewI2C = 0;
			cTrwaTransmisjaI2C &= ~I2C_WEW;
		}
	}
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Callback nadawania I2C. Automatycznie uruchamia drugą część operacji dzielonych
// Parametry: hi2c - wskaźnik na interfejs I2C
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
	if (hi2c->Instance == I2C3)	//magistrala I2C modułów zewnętrznych
	{
		cTrwaTransmisjaI2C |= I2C_ZEW;	//poza wyjatkami rozpoczyna się kolejna transmisja dzielona
		switch (sCzujnikZapisywanyNaI2CExt)
		{
		case TOF_VL53L1:		cTrwaTransmisjaI2C &= ~I2C_ZEW;	break;
		case INA219_NAPIECIE:	INA219_CzytajNapięcie();	break;
		case INA219_PRAD:		INA219_CzytajPrąd();		break;
		case INA226_NAPIECIE:	INA226_CzytajNapięcie();	break;
		case INA226_PRAD:		INA226_CzytajPrąd();		break;
		case LIDAR_BENEWAKE:	cTrwaTransmisjaI2C &= ~I2C_ZEW;	break;	//zakończono operację na magistrali czujników zewnetrznych
		}
		sCzujnikZapisywanyNaI2CExt = 0;
	}

	if (hi2c->Instance == I2C4)		//magistrala I2C modułów wewnętrznych
	{
		cTrwaTransmisjaI2C |= I2C_WEW;	//rozpoczyna się kolejna transmisja dzielona
		switch (sCzujnikZapisywanyNaI2CInt)
		{
		case MAG_IIS_STATUS:	MagIIS_CzytajStatus();	break;	//po zapisie wykonaj operację odczytu
		case MAG_IIS:			MagIIS_CzytajDane();	break;	//po zapisie wykonaj operację odczytu
		case MAG_MMC_STATUS:	MagMMC_CzytajStatus();	break;	//po zapisie wykonaj operację odczytu
		case MAG_MMC:			MagMMC_CzytajDane();	break;	//po zapisie wykonaj operację odczytu
		}
		sCzujnikZapisywanyNaI2CInt = 0;
	}
}



////////////////////////////////////////////////////////////////////////////////
// Callback odbioru I2C
// Parametry: hi2c - wskaźnik na interfejs I2C
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
	if (hi2c->Instance == I2C3)	//magistrala I2C modułów zewnętrznych
	{
		switch (sCzujnikOdczytywanyNaI2CExt)
		{
		case MAG_HMC5883:		sNoweDaneI2C |= MAG_HMC5883;		break;	//magnetometr HMC5883
		case CISN_ROZN_MS2545:	sNoweDaneI2C |= CISN_ROZN_MS2545;	break;	//ciśnienie różnicowe czujnika MS2545DO
		case CISN_TEMP_MS2545:	sNoweDaneI2C |= CISN_TEMP_MS2545;	break;	//ciśnienie różnicowe i temperatura czujnika MS2545DO
		case TOF_VL53L1:		sNoweDaneI2C |= TOF_VL53L1;			break;	//lidar
		case INA219_NAPIECIE:	sNoweDaneI2C |= INA219_NAPIECIE;	break;	//pomiar napięcia
		case INA219_PRAD:		sNoweDaneI2C |= INA219_PRAD;		break;	//pomiar prądu
		case INA226_NAPIECIE:	sNoweDaneI2C |= INA226_NAPIECIE;	break;	//pomiar napięcia
		case INA226_PRAD:		sNoweDaneI2C |= INA226_PRAD;		break;	//pomiar prądu
		case LIDAR_BENEWAKE:	sNoweDaneI2C |= LIDAR_BENEWAKE;		break;	//pomiar wysokości lidarem
		}
		sCzujnikOdczytywanyNaI2CExt = 0;
		cTrwaTransmisjaI2C &= ~I2C_ZEW;	//zakończono operację na magistrali czujników zewnetrznych
		//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);	//Serwo 1 PB9
	}

	if (hi2c->Instance == I2C4)		//magistrala I2C modułów wewnętrznych
	{
		switch (sCzujnikOdczytywanyNaI2CInt)
		{
		case MAG_IIS:			sNoweDaneI2C |= MAG_IIS;			break;
		case MAG_MMC:			sNoweDaneI2C |= MAG_MMC;			break;
		}
		sCzujnikOdczytywanyNaI2CInt = 0;
		cTrwaTransmisjaI2C &= ~I2C_WEW;	//zakończono operację na magistrali czujników wewnetrznych
		//HAL_GPIO_WritePin(GPIOB, GPIO_PIN_9, GPIO_PIN_SET);	//Serwo 1 PB9
	}
}



////////////////////////////////////////////////////////////////////////////////
// Obsługuje obróbkę danych odczytanych z czujników na I2C
// Parametry: sCzujniki - wskaźnik na zmienną z polami bitowymi inforującymi o danych z czujników
// Zwraca: kod błędu
// Czas wykonania: 8/16us
////////////////////////////////////////////////////////////////////////////////
uint8_t ObslugaCzujnikowI2C(uint16_t *sCzujniki)
{
	extern int8_t cDaneMagHMC[6];
	extern int8_t cDaneMagMMC[6];
	extern int8_t cDaneMagIIS[6];
	extern uint8_t cDaneMS4525[5];
	extern int16_t sPomiarMMCH[3], sPomiarMMCL[3];	//wyniki pomiarów dla dodatniego i ujemnego namagnesowania czujnika
	extern uint8_t cRodzajPomiaruMMC;
	extern uint8_t cBuforINA226[3];
	extern uint8_t cBuforINA219[3];
	extern uint8_t cBuforLidaru[ROZMIAR_BUF_LIDARU];
	uint8_t cBłąd = BLAD_OK;
	int16_t sZeZnakiem;
	float fZeZnakiem[3];
	const int8_t cZnakIIS[3] = {1, 1, -1};	//magnetometr 1: odwrotnie jest oś Z
	const int8_t cZnakMMC[3] = {-1, 1, 1};		//magnetometr 2: odwrotnie jest oś X
	const int8_t cZnakHMC[3] = {1, -1, 1};	//magnetometr 3: jest OK
	extern stKorekcjaMag_t stKorekcjaMag1, stKorekcjaMag2, stKorekcjaMag3;

	if (*sCzujniki & MAG_HMC5883)
	{
		//Uwaga! Czujnik HMS5883L ma osie w nietypowej kolejności XZY, więc konwersję trzeba wykonać ręcznie poza pętlą
		sZeZnakiem = (int16_t)cDaneMagHMC[0] * 0x100 + cDaneMagHMC[1];	//oś X
		fZeZnakiem[0] = (float)(sZeZnakiem * cZnakHMC[0]) * CZULOSC_HMC5883;
		sZeZnakiem = (int16_t)cDaneMagHMC[4] * 0x100 + cDaneMagHMC[5];	//oś Y
		fZeZnakiem[1] = (float)(sZeZnakiem * cZnakHMC[1]) * CZULOSC_HMC5883;
		sZeZnakiem = (int16_t)cDaneMagHMC[2] * 0x100 + cDaneMagHMC[3];	//oś Z
		fZeZnakiem[2] = (float)(sZeZnakiem * cZnakHMC[2]) * CZULOSC_HMC5883;
		if ((uDaneCM7.dane.cWykonajPolecenie == POL7_KAL_ZERO_MAGN3) || (uDaneCM7.dane.cWykonajPolecenie == POL7_ZERUJ_EKSTREMA) || (uDaneCM7.dane.cWykonajPolecenie == POL7_KAL_MAGN_ELIPSOIDA))
		{
			for (uint8_t n=0; n<3; n++)
				uDaneCM4.dane.fMagne3[n] = fZeZnakiem[n];			//dane surowe podczas kalibracji magnetometru
		}
		else
			KorygujMagnetometrMetodaDopasowaniaElipsoidy(&stKorekcjaMag3, fZeZnakiem, uDaneCM4.dane.fMagne3);
		*sCzujniki &= ~MAG_HMC5883;	//dane obsłużone
		uDaneCM4.dane.fDługośćWektoraMagn[2] = sqrtf(uDaneCM4.dane.fMagne3[0] * uDaneCM4.dane.fMagne3[0] + uDaneCM4.dane.fMagne3[1] * uDaneCM4.dane.fMagne3[1] + uDaneCM4.dane.fMagne3[2] * uDaneCM4.dane.fMagne3[2]);
		uDaneCM4.dane.sNowyPomiar |= NP_MAG3 | NP_KAL_MAG3;	//jest nowy pomiar
	}

	if (*sCzujniki & CISN_ROZN_MS2545)
	{
		uDaneCM4.dane.fCisnRozn[1] = CisnienieMS2545(cDaneMS4525);
		uDaneCM4.dane.fPredkosc[1] = PredkoscRurkiPrantla(uDaneCM4.dane.fCisnRozn[1], 101315.f);	//dla ciśnienia standardowego. Docelowo zamienić na cisnienie zmierzone
		*sCzujniki &= ~CISN_ROZN_MS2545;	//dane obsłużone
		uDaneCM4.dane.sNowyPomiar |= NP_EXT_IAS;	//jest nowy pomiar
	}

	if (*sCzujniki & CISN_TEMP_MS2545)
	{
		uDaneCM4.dane.fTemper[TEMP_CISR2] = TemperaturaMS2545(cDaneMS4525);	//temperatura zewnetrznego czujnika ciśnienia różnicowego np. MS4525
		uDaneCM4.dane.fCisnRozn[1] = (15 * uDaneCM4.dane.fCisnRozn[1] + CisnienieMS2545(cDaneMS4525)) / 16;
		uDaneCM4.dane.fPredkosc[1] = PredkoscRurkiPrantla(uDaneCM4.dane.fCisnRozn[1], 101315.f);	//dla ciśnienia standardowego. Docelowo zamienić na cisnienie zmierzone
		*sCzujniki &= ~CISN_TEMP_MS2545;	//dane obsłużone
		uDaneCM4.dane.sNowyPomiar |= NP_EXT_IAS;	//jest nowy pomiar
	}

	if (*sCzujniki & MAG_IIS)
	{
		for (uint8_t n=0; n<3; n++)
		{
			sZeZnakiem = (int16_t)cDaneMagIIS[2*n+1] * 0x100 + cDaneMagIIS[2*n];
			fZeZnakiem[n] = (float)(sZeZnakiem * cZnakIIS[n]) * CZULOSC_IIS2MDC;
		}

		if ((uDaneCM7.dane.cWykonajPolecenie == POL7_KAL_ZERO_MAGN1) || (uDaneCM7.dane.cWykonajPolecenie == POL7_ZERUJ_EKSTREMA) || (uDaneCM7.dane.cWykonajPolecenie == POL7_KAL_MAGN_ELIPSOIDA))
		{
			for (uint8_t n=0; n<3; n++)
				uDaneCM4.dane.fMagne1[n] = fZeZnakiem[n];			//dane surowe podczas kalibracji magnetometru
		}
		else
			KorygujMagnetometrMetodaDopasowaniaElipsoidy(&stKorekcjaMag1, fZeZnakiem, uDaneCM4.dane.fMagne1);
		*sCzujniki &= ~MAG_IIS;	//dane obsłużone
		uDaneCM4.dane.fDługośćWektoraMagn[0] = sqrtf(uDaneCM4.dane.fMagne1[0] * uDaneCM4.dane.fMagne1[0] + uDaneCM4.dane.fMagne1[1] * uDaneCM4.dane.fMagne1[1] + uDaneCM4.dane.fMagne1[2] * uDaneCM4.dane.fMagne1[2]);
		uDaneCM4.dane.sNowyPomiar |= NP_MAG1 | NP_KAL_MAG1;	//jest nowy pomiar
	}

	if (*sCzujniki & MAG_MMC)
	{
		for (uint8_t n=0; n<3; n++)
		{
			if (cRodzajPomiaruMMC < SPMMC3416_REFIL_RESET)	//poniżej SPMMC3416_REFIL_RESET będzie obsługa dla SET, powyżej dla RESET
				sPomiarMMCH[n] = (((int16_t)cDaneMagMMC[2*n+1] * 0x100 + cDaneMagMMC[2*n]) - 32768) * cZnakMMC[n];	//czujnik zwraca liczby unsigned z 32768 dla zera
			else
				sPomiarMMCL[n] = (((int16_t)cDaneMagMMC[2*n+1] * 0x100 + cDaneMagMMC[2*n]) - 32768) * cZnakMMC[n];

			//dla zmiany przemagnesowania czyli świeżych pomiarów H+ i H- policz nateżenie pola ziemi bezpośrednio odejmując je od siebie
			if (cRodzajPomiaruMMC != cPoprzedniRodzajPomiaru)
			{
				fZeZnakiem[n] = (float)(sPomiarMMCH[n] - sPomiarMMCL[n]) / 2;
				if (cRodzajPomiaruMMC < SPMMC3416_REFIL_RESET)
					fPoleCzujnkaMMC[n] = fZeZnakiem[n] - sPomiarMMCH[n];	//licz pole namagnesowania czujnika
				else
					fPoleCzujnkaMMC[n] = -fZeZnakiem[n] - sPomiarMMCL[n];
			}
			else	//dla ciagłego pomiaru z jednym typem magnesowania, natężenie pola Ziemi licz odejmując obliczone wcześniej pole czujnika
			{
				if (cRodzajPomiaruMMC < SPMMC3416_REFIL_RESET)
					fZeZnakiem[n] = sPomiarMMCH[n] + fPoleCzujnkaMMC[n];
				else
					fZeZnakiem[n] = (sPomiarMMCL[n] + fPoleCzujnkaMMC[n]) * -1;
			}
			fZeZnakiem[n] *= CZULOSC_MMC34160;
		}
		if ((uDaneCM7.dane.cWykonajPolecenie == POL7_KAL_ZERO_MAGN2) || (uDaneCM7.dane.cWykonajPolecenie == POL7_ZERUJ_EKSTREMA) || (uDaneCM7.dane.cWykonajPolecenie == POL7_KAL_MAGN_ELIPSOIDA))
		{
			for (uint8_t n=0; n<3; n++)
				uDaneCM4.dane.fMagne2[n] = fZeZnakiem[n];	//dane surowe podczas kalibracji magnetometru
		}
		else
			KorygujMagnetometrMetodaDopasowaniaElipsoidy(&stKorekcjaMag2, fZeZnakiem, uDaneCM4.dane.fMagne2);
		cPoprzedniRodzajPomiaru = cRodzajPomiaruMMC;
		*sCzujniki &= ~MAG_MMC;	//dane obsłużone
		uDaneCM4.dane.fDługośćWektoraMagn[1] = sqrtf(uDaneCM4.dane.fMagne2[0] * uDaneCM4.dane.fMagne2[0] + uDaneCM4.dane.fMagne2[1] * uDaneCM4.dane.fMagne2[1] + uDaneCM4.dane.fMagne2[2] * uDaneCM4.dane.fMagne2[2]);
		uDaneCM4.dane.sNowyPomiar |= NP_MAG2 | NP_KAL_MAG2;	//jest nowy pomiar
	}

	if (*sCzujniki & INA226_NAPIECIE)
	{
		uDaneCM4.dane.fNapiecieAku[0] = (float)(((uint16_t)cBuforINA226[0] * 0x100 + cBuforINA226[1]) * INA226_LSB_NAPIECIA);
		*sCzujniki &= ~INA226_NAPIECIE;	//dane obsłużone
	}

	if (*sCzujniki & INA226_PRAD)
	{
		uDaneCM4.dane.fPradAku[0] = (float)(((int16_t)cBuforINA226[0] * 0x100 + cBuforINA226[1]) * INA226_LSB_PRADU);
		*sCzujniki &= ~INA226_PRAD;	//dane obsłużone
	}

	if (*sCzujniki & INA219_NAPIECIE)
	{
		uDaneCM4.dane.fNapiecieAku[1] = (float)(((uint16_t)cBuforINA219[0] * 0x100 + cBuforINA219[1]) * INA219_LSB_NAPIECIA);
		*sCzujniki &= ~INA219_NAPIECIE;	//dane obsłużone
	}

	if (*sCzujniki & INA219_PRAD)
	{
		uDaneCM4.dane.fPradAku[1] = (float)(((int16_t)cBuforINA219[0] * 0x100 + cBuforINA219[1]) * INA219_LSB_PRADU);
		*sCzujniki &= ~INA219_PRAD;	//dane obsłużone
	}

	if (*sCzujniki & LIDAR_BENEWAKE)
	{
		uDaneCM4.dane.st_Lidar.fOdległość = (float)((uint16_t)cBuforLidaru[3] * 0x100 + cBuforLidaru[2]) / 100.0f;	//odległość w [m]
		uDaneCM4.dane.st_Lidar.sNatężenieSygnału = ((uint16_t)cBuforLidaru[5] * 0x100 + cBuforLidaru[4]);	//natężenie sygnału odbitej plamki 0..65535
		uDaneCM4.dane.st_Lidar.fTempCzujnika = (float)((int16_t)cBuforLidaru[7] * 0x100 + cBuforLidaru[6]) / 8.0 - 256 + KELVIN;	//temperatura czujnika [K]
		*sCzujniki &= ~LIDAR_BENEWAKE;	//dane obsłużone
	}

	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja przechwytuje błędy mające być przekazane do CM7. Po upływie zdefinowanego czasu błędy są kasowane
// Parametry: cBłąd - kod błędu do zarejestrowania
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
void PrzechwyćBłąd(uint8_t cBłąd)
{
	if ((cBłąd != BLAD_OK) && (cBłąd != BLAD_GOTOWE) && (cBłąd != BLAD_NIC_DO_ROBOTY))	//pomiń kody nie będące błędami
	{
		uDaneCM4.dane.cBuforBłędów[cIndeksBuforaBłędów] = cBłąd;	//bufor do przechowywania ostatnich błędów przekazywanych z CM4 do CM7
		cIndeksBuforaBłędów++;
		cIndeksBuforaBłędów &= MASKA_LICZNIKA_BLEDOW;
		sLicznikKasowaniaBłędów = TIMEOUT_KASOWANIA_BLEDOW;
	}
	else
	{
		sLicznikKasowaniaBłędów--;
		if (!sLicznikKasowaniaBłędów)
		{
			uDaneCM4.dane.cBuforBłędów[cIndeksKasowaniaBłędów] = BLAD_OK;
			cIndeksKasowaniaBłędów++;
			cIndeksKasowaniaBłędów &= MASKA_LICZNIKA_BLEDOW;
			sLicznikKasowaniaBłędów = TIMEOUT_KASOWANIA_BLEDOW;
		}
	}
}

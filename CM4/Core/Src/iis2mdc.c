//////////////////////////////////////////////////////////////////////////////
//
// AutoPitLot v3.0
// Obsługa magnetometru IIS2MDC na magistrali I2C4
//
// (c) Pit Lab 2025-26
// http://www.pitlab.pl
//////////////////////////////////////////////////////////////////////////////
#include <Fram.h>
#include <IIS2mdc.h>
#include <Main.h>
#include "WymianaCM4.h"
#include "PetlaGlowna.h"
#include <KalibracjaMagMetodaElipsoidy.h>

//Zmienne przesyłane przez I2C4 we współpracy z BDMA a on ma dostęp tylko SRAM4
uint8_t __attribute__ ((aligned (32))) __attribute__((section(".SekcjaSRAM4_CM4")))	cTestMazania[2] = {0x55, 0x55};	//sprawdzam co i kiedy maże po początku pamięci
uint8_t __attribute__ ((aligned (32))) __attribute__((section(".SekcjaSRAM4_CM4")))	cDaneMagIIS[6];		//dane pomiarowe magnetometru IIS
uint8_t __attribute__ ((aligned (32))) __attribute__((section(".SekcjaSRAM4_CM4")))	cStatusIIS;			//status magnetometru IIS
uint8_t __attribute__ ((aligned (32))) __attribute__((section(".SekcjaSRAM4_CM4")))	cPolWychMagIIS[2];	//dane wychodzące aby nie kolidowały z przychodzącymi

extern I2C_HandleTypeDef hi2c4;
extern DMA_HandleTypeDef hdma_i2c4_rx;
extern DMA_HandleTypeDef hdma_i2c4_tx;
extern volatile unia_wymianyCM4_t uDaneCM4;
uint8_t cSekwencjaPomiaruIIS;		//w trakcie tracy wyznacza bieżącą operację w sekwencji pomairowej, w trakcie inicjkalizacji pełni rolę licznika prób inicjalizacji
extern volatile uint16_t sCzujnikOdczytywanyNaI2CInt;	//identyfikator czujnika obsługiwanego na wewnętrznej magistrali I2C: MAG_MMC lub MAG_IIS
extern volatile uint16_t sCzujnikZapisywanyNaI2CInt;
float fPrzesMagn1[3], fSkaloMagn1[3];
extern stKorekcjaMag_t stKorekcjaMag1;


////////////////////////////////////////////////////////////////////////////////
// Wykonaj inicjalizację czujnika IIS2MDC
// Parametry: nic
// Zwraca: kod błędu
// Czas wykonania:
////////////////////////////////////////////////////////////////////////////////
uint8_t InicjujIIS2MDC(void)
{
	uint8_t cBłąd;

	cPolWychMagIIS[0] = PIIS2MDS_WHO_AM_I;
	cBłąd = HAL_I2C_Master_Transmit(&hi2c4, IIS2MDC_I2C_ADR, cPolWychMagIIS, 1, TOUT_I2C4_2B);	//wyślij polecenie odczytu rejestru identyfikacyjnego
	if (!cBłąd)
	{
		cBłąd =  HAL_I2C_Master_Receive(&hi2c4, IIS2MDC_I2C_ADR + I2C_READ, cDaneMagIIS, 1, TOUT_I2C4_2B);		//odczytaj dane
		if (!cBłąd)
		{
			if (cDaneMagIIS[0] == 0x40)
			{
				cPolWychMagIIS[0] = PIIS2MDS_CFG_REG_A;
				cPolWychMagIIS[1] = (0 << 0) |	//MD: Mode of operation of the device: 0=Continuous mode, 1=Single mode, 2 i 3 = Idle mode.
								  (3 << 2) |	//ODR: Output data rate: 0=10Hz, 1=20Hz, 2=50Hz, 3=100Hz
								  (0 << 4) |	//LP: Enables low-power mode: 0=high-resolution mode, 1=low-power mode enabled
								  (0 << 5) |	//SOFT_RST: When this bit is set, the configuration registers and user registers are reset. Flash registers keep their values.
								  (0 << 6) |	//REBOOT: Reboot magnetometer memory content.
								  (1 << 7);		//COMP_TEMP_EN: Enables the magnetometer temperature compensation. For proper operation, this bit must be set to '1'.
				cBłąd = HAL_I2C_Master_Transmit(&hi2c4, IIS2MDC_I2C_ADR, cPolWychMagIIS, 2, TOUT_I2C4_2B);	//wyślij polecenie zapisu konfiguracji

				cPolWychMagIIS[0] = PIIS2MDS_CFG_REG_B;
				cPolWychMagIIS[1] = (1 << 0) |	//LPF Enables low-pass filter: 0=ODR/2, 1=ODR/4
								  (1 << 1) |	//OFF_CANC Enables offset cancellation - patrz nota AN5080
								  (0 << 2) |	//Set_FREQ Selects the frequency of the set pulse: 0=0: set pulse is released every 63 ODR, 1: set pulse is released only at power-on after PD condition)
								  (0 << 3) |	//INT_on_DataOFF If ‘1’, the interrupt block recognition checks data after the hard-iron correction to discover the interrupt
								  (0 << 4);		//OFF_CANC_ONE_SHOT Enables offset cancellation in single measurement mode. The OFF_CANC bit must be set to 1 when enabling offset cancellation in single measurement mode.
				cBłąd |= HAL_I2C_Master_Transmit(&hi2c4, IIS2MDC_I2C_ADR, cPolWychMagIIS, 2, TOUT_I2C4_2B);	//wyślij polecenie zapisu konfiguracji
				if (cBłąd)
					return cBłąd;

				for (uint16_t n=0; n<3; n++)
				{
					//cBłąd |= CzytajFramFloatZWalidacja(FAH_MAGN1_SKLADNIK_X + 4*n, &fPrzesMagn1[n], VMIN_SKLADNIK_MAGN, VMAX_SKLADNIK_MAGN, VDOM_SKLADNIK_MAGN);
					//cBłąd |= CzytajFramFloatZWalidacja(FAH_MAGN1_MNOZNIK_X + 4*n, &fSkaloMagn1[n], VMIN_MNOZNIK_MAGN, VMAX_MNOZNIK_MAGN, VDOM_MNOZNIK_MAGN);
					//jeżeli skalowanie magnetometru nie jest zdefiniowane to przyjmij wspólczynnik skalowania = 1
					//if ((fSkaloMagn1[n] == 0) | (fSkaloMagn1[n] == 0xFF))
						//fSkaloMagn1[n] = 1;
					cBłąd |= CzytajFramFloatZWalidacja(FAH_MAGN1_SKLADNIK_X + 4*n, &stKorekcjaMag1.fPrzesunięcie[n], VMIN_SKLADNIK_MAGN, VMAX_SKLADNIK_MAGN, VDOM_SKLADNIK_MAGN);
					for (uint16_t m=0; m<3; m++)
						cBłąd |= CzytajFramFloatZWalidacja(FAH_MAG1_ELIPSOIDA + 12*n + 4*m, &stKorekcjaMag1.fMacierzKor[n][m], VMIN_MACIERZ_KOR, VMAX_MACIERZ_KOR, VDOM_MACIERZ_KOR);
				}
			}
			else
				cBłąd = BLAD_BRAK_CZUJNIKA;
		}
		else
			cBłąd = BLAD_BRAK_CZUJNIKA;
	}
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Wykonaj jeden element sekwencji potrzebnych do uzyskania pomiaru
// Najlepszy wynik wedlug dokumentacji uzyskuje się wykonując sekwencję: SET, MEASUREMENT, RESET, MEASUREMENT
// Cząstkowe wyniki oprocz natężenia pola zawierają offset. Następnie cząstkowe pomiary należy odjąć od siebie i podzielić przez 2
// Parametry: nic
// Zwraca: kod błędu
// Czas wykonania: pełna pętla zajmuje 170ms -> 5,88Hz
////////////////////////////////////////////////////////////////////////////////
uint8_t ObslugaIIS2MDC(void)
{
	uint8_t cBłąd = BLAD_OK;

	if (uDaneCM4.dane.nBrakCzujnika & INIT_IIS2MDC)
		return BLAD_BRAK_CZUJNIKA;

	if ((uDaneCM4.dane.nZainicjowano & INIT_IIS2MDC) != INIT_IIS2MDC)
	{
		if (cSekwencjaPomiaruIIS < MAX_PROB_INICJALIZACJI)
		{
			cSekwencjaPomiaruIIS++;
			cBłąd = InicjujIIS2MDC();
			if (cBłąd == BLAD_OK)
			{
				uDaneCM4.dane.nZainicjowano |= INIT_IIS2MDC;
				cSekwencjaPomiaruIIS = 0;
			}
		}
		else
		{
			uDaneCM4.dane.nBrakCzujnika |= INIT_IIS2MDC;
			cBłąd = BLAD_BRAK_CZUJNIKA;
		}
		return cBłąd;
	}

	switch (cSekwencjaPomiaruIIS)
	{
	case 0:
		cPolWychMagIIS[0] = PIIS2MDS_STATUS_REG;
		cBłąd = HAL_I2C_Master_Seq_Transmit_DMA(&hi2c4, IIS2MDC_I2C_ADR, cPolWychMagIIS, 1, I2C_FIRST_FRAME);	//wyślij polecenie odczytu statusu nie kończąc transferu STOP-em
		sCzujnikZapisywanyNaI2CInt = MAG_IIS_STATUS;	//po zapisie wykonaj operację odczytu
		break;

	case 1:
		if (cStatusIIS & 0x08)	//3 najmłodsze bity statusu to: new data available dla każdej osi, bit 4 to komplet nowych danych - sprawdzamy komplet
		{
			cPolWychMagIIS[0] = PIIS2MDS_OUTX_L_REG;	//;
			cBłąd = HAL_I2C_Master_Seq_Transmit_DMA(&hi2c4, IIS2MDC_I2C_ADR, cPolWychMagIIS, 1, I2C_FIRST_FRAME);	//wyślij polecenie odczytu pomiarów nie kończąc transferu STOP-em
			sCzujnikZapisywanyNaI2CInt = MAG_IIS;	//po zapisie wykonaj operację odczytu
		}
		else
			cSekwencjaPomiaruIIS -= 2;	//wróć do odczytu statusu
		break;

	default: break;
	}
	cSekwencjaPomiaruIIS++;
	cSekwencjaPomiaruIIS &= 0x01;
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Polecenie będące drugą częścią sekwencji podzielonej operacji odczytu statusu.
// Będzie uruchomione w callbacku zakończenia operacji wysłania polecenia odczytu statusu
// Parametry: nic
// Zwraca: kod błędu
// Czas wykonania:
////////////////////////////////////////////////////////////////////////////////
uint8_t MagIIS_CzytajStatus(void)
{
	sCzujnikOdczytywanyNaI2CInt = 0;	//nie interpretuj odczytanych danych jako wyniku pomiaru
	return HAL_I2C_Master_Seq_Receive_DMA(&hi2c4, IIS2MDC_I2C_ADR + I2C_READ, &cStatusIIS, 1, I2C_LAST_FRAME);		//odczytaj status i zakończ STOP
}



////////////////////////////////////////////////////////////////////////////////
// Polecenie będące drugą częścią sekwencji podzielonej operacji odczytu dnych.
// Będzie uruchomione w callbacku zakończenia operacji wysłania polecenia odczytu danych
// Parametry: nic
// Zwraca: kod błędu
// Czas wykonania:
////////////////////////////////////////////////////////////////////////////////
uint8_t MagIIS_CzytajDane(void)
{
	sCzujnikOdczytywanyNaI2CInt = MAG_IIS;		//w callbacku interpretuj odczytane dane jako pomiar magnetometru IIS
	return HAL_I2C_Master_Seq_Receive_DMA(&hi2c4, IIS2MDC_I2C_ADR + I2C_READ, cDaneMagIIS, 6, I2C_LAST_FRAME);		//odczytaj dane i zakończ STOP
}

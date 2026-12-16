//////////////////////////////////////////////////////////////////////////////
//
// AutoPitLot v3.0
// Filtr Kalmana o 10-elementowym wektorze stanu zawierajacym: 4 skłądowe kwaternionu opisującego orientację oraz po 3 błędy pozycji zera 2 żyroskopów
// Filtr aktualizowany jest prędkościami kątowymi z żyroskopów, wektorem przyspieszenia z akcelerometru oraz wektorem magnetycznym z magnetometru
//
// (c) PitLab 2026
// https://www.pitlab.pl
//////////////////////////////////////////////////////////////////////////////
#include <KalmanKatow10X9Z.h>
#include "kwaterniony.h"
#include "Wspolne.h"
#include <math.h>

//Wynik mnożenia macierzy ma rozmiar wierszy drugiej x kolumn pierwszej

//zmienne z przedrostkiem f oznaczaja macierze lub wektory na liczbach float
static float32_t fX[KKSTAN];					//wektor stanu: 0..3=kwaternion orientacji, 4..6= błędy prędkości kątowych
static float32_t fYży[KKPOMR];					//wektor innowacji biasów żyroskopów
static float32_t fYa1[KKPOMR];					//wektor innowacji akcelerometru 1
static float32_t fYa2[KKPOMR];					//wektor innowacji akcelerometru 2
static float32_t fYm1[KKPOMR];					//wektor innowacji magnetometru 1
static float32_t fYm2[KKPOMR];					//wektor innowacji magnetometru 2
static float32_t fYm3[KKPOMR];					//wektor innowacji magnetometru 3
static float32_t fF[KKSTAN][KKSTAN];			//macierz przejścia wektora stanu
static float32_t fP[KKSTAN][KKSTAN];			//macierz kowariancji predykcji
static float32_t fRży[KKPOMR][KKPOMR];			//macierz kowariancji pomiaru biasu żyroskopów
static float32_t fRa1[KKPOMR][KKPOMR];			//macierz kowariancji pomiaru wektora przyspieszenia 1
static float32_t fRa2[KKPOMR][KKPOMR];			//macierz kowariancji pomiaru wektora przyspieszenia 2
static float32_t fRm1[KKPOMR][KKPOMR];			//macierz kowariancji pomiaru wektora magnetycznego 1
static float32_t fRm2[KKPOMR][KKPOMR];			//macierz kowariancji pomiaru wektora magnetycznego 2
static float32_t fRm3[KKPOMR][KKPOMR];			//macierz kowariancji pomiaru wektora magnetycznego 3
static float32_t fG[KKSTAN][KKPOMR];			//macierz sterująca
static float32_t fQ[KKSTAN][KKSTAN];			//macierz szumu procesu
static float32_t fI[KKSTAN][KKSTAN];			//macierz jednostkowa
static float32_t fHży[KKPOMR][KKSTAN];			//macierz obserwacji biasów żyroskopów
static float32_t fHa1[KKPOMR][KKSTAN];			//macierz obserwacji przyspieszenia 1
static float32_t fHa2[KKPOMR][KKSTAN];			//macierz obserwacji przyspieszenia 2
static float32_t fHm1[KKPOMR][KKSTAN];			//macierz obserwacji wektora magnetycznego 1
static float32_t fHm2[KKPOMR][KKSTAN];			//macierz obserwacji wektora magnetycznego 2
static float32_t fHm3[KKPOMR][KKSTAN];			//macierz obserwacji wektora magnetycznego 3
static float32_t fKży[KKSTAN][KKPOMR];			//macierz wzmocnień Kalmana dla biasu żyroskopów
static float32_t fKa1[KKSTAN][KKPOMR];			//macierz wzmocnień Kalmana dla akcelerometru 1
static float32_t fKa2[KKSTAN][KKPOMR];			//macierz wzmocnień Kalmana dla akcelerometru 1
static float32_t fKm1[KKSTAN][KKPOMR];			//macierz wzmocnień Kalmana dla magnetometru 1
static float32_t fKm2[KKSTAN][KKPOMR];			//macierz wzmocnień Kalmana dla magnetometru 2
static float32_t fKm3[KKSTAN][KKPOMR];			//macierz wzmocnień Kalmana dla magnetometru 3

//macierze robocze do przechowywania wyników pośrednich
static float32_t fPH[KKSTAN][KKPOMR];		//macierz [Stan x Pomiar] na wyniki pośrednie

static float32_t fTempSPA[KKSTAN][KKPOMR];	//macierz [Stan x Pomiar] na wyniki pośrednie A
static float32_t fTempPSA[KKPOMR][KKSTAN];	//macierz [Pomiar x Stan] na wyniki pośrednie A
static float32_t fTempPPA[KKPOMR][KKPOMR];	//macierz [Pomiar x Pomiar] na wyniki pośrednie A
static float32_t fTempPPB[KKPOMR][KKPOMR];	//macierz [Pomiar x Pomiar] na wyniki pośrednie B
static float32_t fTempSSA[KKSTAN][KKSTAN];	//macierz [Stan x Stan] na wyniki pośrednie A
static float32_t fTempSSB[KKSTAN][KKSTAN];	//macierz [Stan x Stan] na wyniki pośrednie B
static float32_t fTempSSC[KKSTAN][KKSTAN];	//macierz [Stan x Stan] na wyniki pośrednie C
static float32_t fTempS1A[KKSTAN];			//wektor [Stan] na wyniki pośrednie A
static float32_t fTempS1B[KKSTAN];			//wektor [Stan] na wyniki pośrednie B

//zmienne z przedrostkiem m oznaczają macierze (lub wektory) w formacie biblioteki ARM DSP
static arm_matrix_instance_f32 mX   = {KKSTAN, 1, fX};					//wektor stanu
static arm_matrix_instance_f32 mYży = {KKPOMR, 1, fYży};				//wektor innowacji biasów żyroskopów
static arm_matrix_instance_f32 mYa1 = {KKPOMR, 1, fYa1};				//wektor innowacji akcelerometru 1
static arm_matrix_instance_f32 mYa2 = {KKPOMR, 1, fYa2};				//wektor innowacji akcelerometru 2
static arm_matrix_instance_f32 mYm1 = {KKPOMR, 1, fYm1};				//wektor innowacji magnetometru 1
static arm_matrix_instance_f32 mYm2 = {KKPOMR, 1, fYm2};				//wektor innowacji magnetometru 2
static arm_matrix_instance_f32 mYm3 = {KKPOMR, 1, fYm3};				//wektor innowacji magnetometru 3
static arm_matrix_instance_f32 mF   = {KKSTAN, KKSTAN, &fF[0][0]};		//macierz przejścia wektora stanu
static arm_matrix_instance_f32 mP   = {KKSTAN, KKSTAN, &fP[0][0]};		//macierz kowariancji predykcji
static arm_matrix_instance_f32 mRży = {KKPOMR, KKPOMR, &fRży[0][0]};	//macierz kowariancji pomiaru biasu żyroskopów
static arm_matrix_instance_f32 mRa1 = {KKPOMR, KKPOMR, &fRa1[0][0]};	//macierz kowariancji pomiaru przyspieszenia
static arm_matrix_instance_f32 mRa2 = {KKPOMR, KKPOMR, &fRa2[0][0]};	//macierz kowariancji pomiaru przyspieszenia
static arm_matrix_instance_f32 mRm1 = {KKPOMR, KKPOMR, &fRm1[0][0]};	//macierz kowariancji pomiaru magnetometru
static arm_matrix_instance_f32 mRm2 = {KKPOMR, KKPOMR, &fRm2[0][0]};	//macierz kowariancji pomiaru magnetometru
static arm_matrix_instance_f32 mRm3 = {KKPOMR, KKPOMR, &fRm3[0][0]};	//macierz kowariancji pomiaru magnetometru
static arm_matrix_instance_f32 mG   = {KKSTAN, KKPOMR, &fG[0][0]};		//macierz sterująca
static arm_matrix_instance_f32 mQ   = {KKSTAN, KKSTAN, &fQ[0][0]};		//macierz szumu procesu
static arm_matrix_instance_f32 mI   = {KKSTAN, KKSTAN, &fI[0][0]};		//macierz jednostkowa
static arm_matrix_instance_f32 mHży = {KKPOMR, KKSTAN, &fHży[0][0]};	//macierz obserwacji biasów żyroskopów
static arm_matrix_instance_f32 mHa1 = {KKPOMR, KKSTAN, &fHa1[0][0]};	//macierz obserwacji wektora przyspieszenia
static arm_matrix_instance_f32 mHa2 = {KKPOMR, KKSTAN, &fHa2[0][0]};	//macierz obserwacji wektora przyspieszenia
static arm_matrix_instance_f32 mHm1 = {KKPOMR, KKSTAN, &fHm1[0][0]};	//macierz obserwacji wektora magnetycznego
static arm_matrix_instance_f32 mHm2 = {KKPOMR, KKSTAN, &fHm2[0][0]};	//macierz obserwacji wektora magnetycznego
static arm_matrix_instance_f32 mHm3 = {KKPOMR, KKSTAN, &fHm3[0][0]};	//macierz obserwacji wektora magnetycznego
static arm_matrix_instance_f32 mKży = {KKSTAN, KKPOMR, &fKży[0][0]};	//macierz wzmocnień Kalmana dla biasu żyroskopów
static arm_matrix_instance_f32 mKa1 = {KKSTAN, KKPOMR, &fKa1[0][0]};	//macierz wzmocnień Kalmana czujnika IMU
static arm_matrix_instance_f32 mKa2 = {KKSTAN, KKPOMR, &fKa2[0][0]};	//macierz wzmocnień Kalmana czujnika IMU
static arm_matrix_instance_f32 mKm1 = {KKSTAN, KKPOMR, &fKm1[0][0]};	//macierz wzmocnień Kalmana czujnika magnetometru
static arm_matrix_instance_f32 mKm2 = {KKSTAN, KKPOMR, &fKm2[0][0]};	//macierz wzmocnień Kalmana czujnika magnetometru
static arm_matrix_instance_f32 mKm3 = {KKSTAN, KKPOMR, &fKm3[0][0]};	//macierz wzmocnień Kalmana czujnika magnetometru

static arm_matrix_instance_f32 mPH  = {KKSTAN, KKPOMR, &fPH[0][0]};		//macierz SxPa na iloczyn P*H
static arm_matrix_instance_f32 mTempSPA  = {KKSTAN, KKPOMR, &fTempSPA[0][0]};
static arm_matrix_instance_f32 mTempPSA  = {KKPOMR, KKSTAN, &fTempPSA[0][0]};
static arm_matrix_instance_f32 mTempPPA = {KKPOMR, KKPOMR, &fTempPPA[0][0]};	//macierz Pc x Pc na wyniki pośrednie A
static arm_matrix_instance_f32 mTempPPB = {KKPOMR, KKPOMR, &fTempPPB[0][0]};	//macierz Pc x Pc na wyniki pośrednie B
static arm_matrix_instance_f32 mTempSSA  = {KKSTAN, KKSTAN, &fTempSSA[0][0]};	//macierz S x S na wyniki pośrednie A
static arm_matrix_instance_f32 mTempSSB  = {KKSTAN, KKSTAN, &fTempSSB[0][0]};	//macierz S x S na wyniki pośrednie B
static arm_matrix_instance_f32 mTempSSC  = {KKSTAN, KKSTAN, &fTempSSC[0][0]};	//macierz S x S na wyniki pośrednie C
static arm_matrix_instance_f32 mTempS1A  = {KKSTAN, 1, fTempS1A};				//macierz Sx1 na wyniki pośrednie A
static arm_matrix_instance_f32 mTempS1B  = {KKSTAN, 1, fTempS1B};				//macierz Sx1 na wyniki pośrednie B

float fRefMagX;	//układ odniesienia pola magnetycznego
float fRefMagY;
float fRefMagZ;
float fWariancjaPomiaruŻyro1, fWariancjaPomiaruŻyro2, fWariancjaProcesuŻyro;

stKatyRozszerz_t stKatyRozszerzone = {0};
float fOmega[3];	//rzeczywista prędkość kątowa żyrsoskopów
float fNormaOmega;	//długość wektorów prędkości kątowej
float32_t fKwaternionNieZnormalizowany[KWATER];	//kwaternion kąta orientacji przed normalizacją

////////////////////////////////////////////////////////////////////////////////
// Funkcja inicjuje rozszerzony filtr Kalmana dla kwaternionu kątów orientacji i błędów żyroskopów
// Parametry: *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t InicjujFiltrKalmanaKątów10X9Z(stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;

	dane->nZainicjowano |= INIT_KALMAN_KATOW;

	//inicjuj pierwszy pomiar i wektor stanu
	KatyNaKwaternion(dane->fKątAkcel, fX);		//przelicz kąty obliczone trygonometrią na kwaternion początkowy
	//KwaternionNaKąty(fX, fYa);		//test konwersji kąt - kwaternion - kąt

	for (uint8_t n=KWATER; n<KKSTAN; n++)
		fX[n] = 0.0f;	//błąd pomiaru prędkosci kątowej

	arm_mat_init_f32(&mX, KKSTAN, 1, fX);
	arm_mat_init_f32(&mYa1, KKPOMR, 1, fYa1);
	arm_mat_init_f32(&mYa2, KKPOMR, 1, fYa2);
	arm_mat_init_f32(&mYm1, KKPOMR, 1, fYm1);
	arm_mat_init_f32(&mYm2, KKPOMR, 1, fYm2);
	arm_mat_init_f32(&mYm3, KKPOMR, 1, fYm3);

	memset(fF, 0, sizeof(float) * KKSTAN * KKSTAN);	//wypełnij zerami macierz przejścia
	arm_mat_init_f32(&mF, KKSTAN, KKSTAN, &fF[0][0]);

	//początkowa wariancja predykcji
	memset(fP, 0, sizeof(float) * KKSTAN * KKSTAN);
	for (uint8_t n=0; n<KWATER; n++)
		fP[n][n] = WARIANCJA_PROCESU_ZYRO;
	for (uint8_t n=KWATER; n<KWATER+KKPOMR; n++)
		fP[n][n] = WARIANCJA_POMIARU_ZYRO1;
	for (uint8_t n=KWATER+KKPOMR; n<KKSTAN; n++)
		fP[n][n] = WARIANCJA_POMIARU_ZYRO2;
	arm_mat_init_f32(&mP, KKSTAN, KKSTAN, &fP[0][0]);

	//inicjalizacja macierzy wariancji procesu
	memset(fQ, 0, sizeof(float) * KKSTAN * KKSTAN);	//wypełnij zerami
	arm_mat_init_f32(&mQ, KKSTAN, KKSTAN, &fQ[0][0]);

	memset(fRży, 0, sizeof(float) * KKPOMR * KKPOMR);
	for (uint8_t n=0; n<KKPOMR; n++)
		fRży[n][n] = WARIANCJA_POMIARU_ZYRO1 + WARIANCJA_POMIARU_ZYRO2;
	arm_mat_init_f32(&mRży, KKPOMR, KKPOMR, &fRży[0][0]);

	//inicjalizacja macierzy wariancji pomiaru akcelerometrem
	memset(fRa1, 0, sizeof(float) * KKPOMR * KKPOMR);
	for (uint8_t n=0; n<KKPOMR; n++)
		fRa1[n][n] = WARIANCJA_POMIARU_ACEL1;
	arm_mat_init_f32(&mRa1, KKPOMR, KKPOMR, &fRa1[0][0]);

	memset(fRa2, 0, sizeof(float) * KKPOMR * KKPOMR);
	for (uint8_t n=0; n<KKPOMR; n++)
		fRa2[n][n] = WARIANCJA_POMIARU_ACEL2;
	arm_mat_init_f32(&mRa2, KKPOMR, KKPOMR, &fRa2[0][0]);

	memset(fRm1, 0, sizeof(float) * KKPOMR * KKPOMR);
	for (uint8_t n=0; n<KKPOMR; n++)
		fRm1[n][n] = WARIANCJA_POMIARU_MAGN1;
	arm_mat_init_f32(&mRm1, KKPOMR, KKPOMR, &fRm1[0][0]);

	memset(fRm2, 0, sizeof(float) * KKPOMR * KKPOMR);
	for (uint8_t n=0; n<KKPOMR; n++)
		fRm2[n][n] = WARIANCJA_POMIARU_MAGN2;
	arm_mat_init_f32(&mRm2, KKPOMR, KKPOMR, &fRm2[0][0]);

	memset(fRm3, 0, sizeof(float) * KKPOMR * KKPOMR);
	for (uint8_t n=0; n<KKPOMR; n++)
		fRm3[n][n] = WARIANCJA_POMIARU_MAGN3;
	arm_mat_init_f32(&mRm3, KKPOMR, KKPOMR, &fRm3[0][0]);

	//inicjalizacja macierzy sterowania
	memset(fG, 0, sizeof(float) * KKSTAN * KKPOMR);	//wypełnij zerami
	arm_mat_init_f32(&mG, KKSTAN, KKPOMR, &fG[0][0]);

	//inicjalziacja macierzy jednostkowej
	memset(fI, 0, sizeof(float) * KKSTAN * KKSTAN);	//wypełnij zerami
	for (uint8_t n=0; n<KKSTAN; n++)
		fI[n][n] = 1.0f;
	arm_mat_init_f32(&mI, KKSTAN, KKSTAN, &fI[0][0]);

	memset(fHży, 0, sizeof(float) * KKPOMR * KKSTAN);
	for (uint8_t n=0; n<KKPOMR; n++)
	{
	    fHży[n][4+n] =  1.0f;
	    fHży[n][7+n] = -1.0f;
	}
	arm_mat_init_f32(&mHży, KKPOMR, KKSTAN, &fHży[0][0]);
	memset(fHa1, 0, sizeof(float) * KKPOMR * KKSTAN);
	arm_mat_init_f32(&mHa1, KKPOMR, KKSTAN, &fHa1[0][0]);	//macierz obserwacji wektora przyspieszenia 1
	memset(fHa2, 0, sizeof(float) * KKPOMR * KKSTAN);
	arm_mat_init_f32(&mHa2, KKPOMR, KKSTAN, &fHa2[0][0]);	//macierz obserwacji wektora przyspieszenia 2
	memset(fHm1, 0, sizeof(float) * KKPOMR * KKSTAN);
	arm_mat_init_f32(&mHm1, KKPOMR, KKSTAN, &fHm1[0][0]);	//macierz obserwacji wektora magnetycznego 1
	memset(fHm2, 0, sizeof(float) * KKPOMR * KKSTAN);
	arm_mat_init_f32(&mHm2, KKPOMR, KKSTAN, &fHm2[0][0]);	//macierz obserwacji wektora magnetycznego 2
	memset(fHm3, 0, sizeof(float) * KKPOMR * KKSTAN);
	arm_mat_init_f32(&mHm3, KKPOMR, KKSTAN, &fHm3[0][0]);	//macierz obserwacji wektora magnetycznego 3

	memset(fKży, 0, sizeof(float) * KKSTAN * KKPOMR);
	arm_mat_init_f32(&mKży, KKSTAN, KKPOMR, &fKży[0][0]);
	memset(fKa1, 0, sizeof(float) * KKSTAN * KKPOMR);
	arm_mat_init_f32(&mKa1, KKSTAN, KKPOMR, &fKa1[0][0]);	//macierz wzmocnień Kalmana
	memset(fKa2, 0, sizeof(float) * KKSTAN * KKPOMR);
	arm_mat_init_f32(&mKa2, KKSTAN, KKPOMR, &fKa2[0][0]);
	memset(fKm1, 0, sizeof(float) * KKSTAN * KKPOMR);
	arm_mat_init_f32(&mKm1, KKSTAN, KKPOMR, &fKm1[0][0]);
	memset(fKm2, 0, sizeof(float) * KKSTAN * KKPOMR);
	arm_mat_init_f32(&mKm2, KKSTAN, KKPOMR, &fKm2[0][0]);
	memset(fKm3, 0, sizeof(float) * KKSTAN * KKPOMR);
	arm_mat_init_f32(&mKm3, KKSTAN, KKPOMR, &fKm3[0][0]);

	memset(fPH, 0, sizeof(float) * KKSTAN * KKPOMR);
	arm_mat_init_f32(&mPH, KKSTAN, KKPOMR, &fPH[0][0]);

	memset(fTempPPA, 0, sizeof(float) * KKPOMR * KKPOMR);
	arm_mat_init_f32(&mTempPPA, KKPOMR, KKPOMR, &fTempPPA[0][0]);

	memset(fTempPPB, 0, sizeof(float) * KKPOMR * KKPOMR);
	arm_mat_init_f32(&mTempPPB, KKPOMR, KKPOMR, &fTempPPB[0][0]);

	memset(fTempSPA, 0, sizeof(float) * KKSTAN * KKPOMR);
	arm_mat_init_f32(&mTempSPA, KKSTAN, KKPOMR, &fTempSPA[0][0]);

	memset(fTempPSA, 0, sizeof(float) * KKPOMR * KKSTAN);
	arm_mat_init_f32(&mTempPSA, KKPOMR, KKSTAN, &fTempPSA[0][0]);

	memset(fTempSSA, 0, sizeof(float) * KKSTAN * KKSTAN);
	arm_mat_init_f32(&mTempSSA, KKSTAN, KKSTAN, &fTempSSA[0][0]);

	memset(fTempSSB, 0, sizeof(float) * KKSTAN * KKSTAN);
	arm_mat_init_f32(&mTempSSB, KKSTAN, KKSTAN, &fTempSSB[0][0]);

	memset(fTempSSC, 0, sizeof(float) * KKSTAN * KKSTAN);
	arm_mat_init_f32(&mTempSSC, KKSTAN, KKSTAN, &fTempSSC[0][0]);

	memset(fTempS1A, 0, sizeof(float) * KKSTAN * 1);
	arm_mat_init_f32(&mTempS1A, KKSTAN, 1, &fTempS1A[0]);
	memset(fTempS1B, 0, sizeof(float) * KKSTAN * 1);
	arm_mat_init_f32(&mTempS1B, KKSTAN, 1, &fTempS1B[0]);

	//układ odniesienia pola magnetycznego
	fRefMagX = cosf(INKLINACJA_MAG) * cosf(DEKLINACJA_MAG);
	fRefMagY = cosf(INKLINACJA_MAG) * sinf(DEKLINACJA_MAG);
	fRefMagZ = sinf(INKLINACJA_MAG);

	//Udostępnij stałe jako zmienne by móc dostrajać filtr bez rekompilacji
	fWariancjaProcesuŻyro = WARIANCJA_PROCESU_ZYRO;	//określa jak szybko może przesuwać sie poziom zera żyroskopu
	fWariancjaPomiaruŻyro1 = WARIANCJA_POMIARU_ZYRO1;	//określa jak szybko może zmieniać sie pomiar żyroskopu
	fWariancjaPomiaruŻyro2 = WARIANCJA_POMIARU_ZYRO2;
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja estymuje nowe wartości wektora stanu ze etapu (n) na (n+1)
// x(n+1) = f(x, u) = w. Funkcja f buduje i normalizuje kwaternion na podstawie prędkosci kątowych żyroskopu
// oraz wykonuje predykcję kowariancji (niepewności) nowej wartości:
// P(n+1) = F * P(n) * F^T + Q
// Parametry:
// *fPredkościKątowe - wskaźnik na prędkości kątowe z żyroskopów lub symulacji
// *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t PredykcjaFiltraKalmanaKątów10X9Z(float *fPredkościKątowe1, float *fPredkościKątowe2, stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;
	float32_t fDeltaCzasu = (float32_t)dane->ndT / 1e6;
	uint8_t cBias1_OK, cBias2_OK;

	//odrzuć predykcje gdy czas obiegu pętli znacznie odbiega od normy
	if ((fDeltaCzasu < 5e-6) || (fDeltaCzasu > 0.1f))
		return BLAD_ZLE_DANE;

	//1. Predykcja kwaternionu zawierajacego estymatę nowej wartości kątów orientacji
	//1.1 Obliczenie prędkości kątowej omega = omega_pomiaru - bład_dryftu_żyro
	for (uint8_t n=0; n<3; n++)
	{
		//dryft żyroskopu musi być poprawną liczbą nie większą od 2 Pi
		cBias1_OK = isfinite(fX[4+n]) && (fabs(fX[4+n]) <= 2*M_PI);
		cBias2_OK = isfinite(fX[7+n]) && (fabs(fX[7+n]) <= 2*M_PI);
		if (cBias1_OK && cBias2_OK)
			fOmega[n] = (*(fPredkościKątowe1 + n) - fX[4+n] + *(fPredkościKątowe2 + n) - fX[7+n]) / 2;
		else if (cBias1_OK)
			fOmega[n] = *(fPredkościKątowe1 + n) - fX[4+n];
		else if (cBias2_OK)
			fOmega[n] = *(fPredkościKątowe2 + n) - fX[7+n];
		else
			fOmega[n] = (*(fPredkościKątowe1 + n) + *(fPredkościKątowe2 + n)) / 2;	//jeżeli błąd jest niewłaściwą liczbą  to go nie używaj aby nie eskalować błędów numerycznych
	}

	//długość wektora prędkosci kątowej
	fNormaOmega = sqrtf(fOmega[0] * fOmega[0] + fOmega[1] * fOmega[1] + fOmega[2] * fOmega[2]);

	//sprawdź czy kwaternion jest zerem
	if (fX[0] == 0)
	{
		if ((fX[1] == 0) && (fX[2] == 0) && (fX[3] == 0))
			fX[0] = 1.0f; //napraw kwaternion
	}

	//jeżeli biasy są uszkodzone to je napraw
	for (uint8_t n=KWATER; n<KKSTAN; n++)
	{
		if (isnan(fX[n]))
		{
			fX[n] = 0.0f;
			cBłąd = BLAD_KOREKCJA_NAN;
		}
	}

	//jeżeli macierz P jest NaN to ją inicjuj
	if (isnan(fP[0][0]))
	{
		memset(fP, 0, sizeof(float) * KKSTAN * KKSTAN);
		cBłąd = BLAD_KOREKCJA_NAN;
	}

	//Macierz F przejścia wektora stanu: F = I + 0.5 * Omega * dt - wymaga zasilenie starym kwaternionem, więc wypełniam ją jeszcze przed predykcją
	fF[0][0] =  1.0f;
	fF[0][1] = -0.5f * fOmega[0] * fDeltaCzasu;
	fF[0][2] = -0.5f * fOmega[1] * fDeltaCzasu;
	fF[0][3] = -0.5f * fOmega[2] * fDeltaCzasu;

	fF[1][0] =  0.5f * fOmega[0] * fDeltaCzasu;
	fF[1][1] =  1.0f;
	fF[1][2] =  0.5f * fOmega[2] * fDeltaCzasu;
	fF[1][3] = -0.5f * fOmega[1] * fDeltaCzasu;

	fF[2][0] =  0.5f * fOmega[1] * fDeltaCzasu;
	fF[2][1] = -0.5f * fOmega[2] * fDeltaCzasu;
	fF[2][2] =  1.0f;
	fF[2][3] =  0.5f * fOmega[0] * fDeltaCzasu;

	fF[3][0] =  0.5f * fOmega[2] * fDeltaCzasu;
	fF[3][1] =  0.5f * fOmega[1] * fDeltaCzasu;
	fF[3][2] = -0.5f * fOmega[0] * fDeltaCzasu;
	fF[3][3] =  1.0f;

	 //Pochodne kwaternionu względem biasu ou żyroskopów
	fF[0][4] = fF[0][7] =  0.25f * fX[1] * fDeltaCzasu;
	fF[0][5] = fF[0][8] =  0.25f * fX[2] * fDeltaCzasu;
	fF[0][6] = fF[0][9] =  0.25f * fX[3] * fDeltaCzasu;

	fF[1][4] = fF[1][7] = -0.25f * fX[0] * fDeltaCzasu;
	fF[1][5] = fF[1][8] =  0.25f * fX[3] * fDeltaCzasu;
	fF[1][6] = fF[1][9] = -0.25f * fX[2] * fDeltaCzasu;

	fF[2][4] = fF[2][7] = -0.25f * fX[3] * fDeltaCzasu;
	fF[2][5] = fF[2][8] = -0.25f * fX[0] * fDeltaCzasu;
	fF[2][6] = fF[2][9] =  0.25f * fX[1] * fDeltaCzasu;

	fF[3][4] = fF[3][7] =  0.25f * fX[2] * fDeltaCzasu;
	fF[3][5] = fF[3][8] = -0.25f * fX[1] * fDeltaCzasu;
	fF[3][6] = fF[3][9] = -0.25f * fX[0] * fDeltaCzasu;

	//Błąd płynięcia zera żyroskopu jest losowy
	for (uint8_t n=KWATER; n<KKSTAN; n++)
		fF[n][n] = 1.0f;

	//Predykcja kwaternionu
	fTempS1A[0] = fX[0] + fDeltaCzasu * 0.5f * (-fX[1] * fOmega[0] - fX[2] * fOmega[1] - fX[3] * fOmega[2]);	//kwaternion w:
	fTempS1A[1] = fX[1] + fDeltaCzasu * 0.5f * ( fX[0] * fOmega[0] + fX[2] * fOmega[2] - fX[3] * fOmega[1]);	//kwaternion x: qx = q0 * omega_x + qy * omega_z - qz * omega_y
	fTempS1A[2] = fX[2] + fDeltaCzasu * 0.5f * ( fX[0] * fOmega[1] + fX[3] * fOmega[0] - fX[1] * fOmega[2]);	//kwaternion y: qy = q0 * omega_y + qz * omega_x + qx * omega_z
	fTempS1A[3] = fX[3] + fDeltaCzasu * 0.5f * ( fX[0] * fOmega[2] + fX[1] * fOmega[1] - fX[2] * fOmega[0]);	//kwaternion z: qz = q0 * omega_z + qx * omega_y + qy * omega_x

	//zachowaj nieznormalizowany kwaternion
	for (uint8_t n=0; n<KWATER; n++)
		fKwaternionNieZnormalizowany[n] = fTempS1A[n];

	//zachowaj nieznormalizowany kwaternion
	for (uint8_t n=0; n<KWATER; n++)
		fKwaternionNieZnormalizowany[n] = fTempS1B[n];

	cBłąd |= NormalizujWektor(fTempS1A, fTempS1B, KWATER);

	//przepisz znormalizowany kwaternion ponownie do wektora stanu X
	for (uint8_t n=0; n<KWATER; n++)
		fX[n] = fTempS1B[n];

	//Przepisz wynik predykcji do zmiennych wynikowych
	for (uint8_t n=0; n<KKSTAN; n++)
		dane->stKalmanKąta.fX[n] = fX[n];

	//oblicz kąty orientacji z kwaternionu
	KwaternionNaKąty(fX, dane->stBSP.fKatIMU);	//są przeskoki wartosci dwóch kątów
	//KwaternionNaKąty3(fX, dane->stBSP.fKatIMU, &stKatyRozszerzone);

	//przygotuj prędkość kątową z usunietym biasem
	for (uint8_t n=0; n<3; n++)
		dane->stBSP.fZyro[n] = (dane->fZyroKal1[n] - fX[n+4] + dane->fZyroKal2[n] - fX[n+7]) / 2;

	//2 Oblicz predykcję kowariancji (niepewności) nowej wartości:  P(n+1) = F * P(n) * F^T + Q
	//Obliczenie szumu procesu Q składajacego się z szumu kwaterniony na który wpływa żyroskop i szumu błędu żyroskopów
	//Najpierw szum procesu dla żyroskopu wpływającego na kwaternion: Qzyro = Gg * Qg * Gg^T
	memset(fTempPPA, 0, sizeof(float) * KKPOMR * KKPOMR);	//wypełnij zerami macierz roboczą Qg
	fTempPPA[0][0] = fDeltaCzasu * (fWariancjaPomiaruŻyro1 + fWariancjaPomiaruŻyro2) / 4;	//stała wariancji szumu pomiaru jak zmienna aby można ją było zmieniać w trakcie pracy
	fTempPPA[1][1] = fDeltaCzasu * (fWariancjaPomiaruŻyro1 + fWariancjaPomiaruŻyro2) / 4;
	fTempPPA[2][2] = fDeltaCzasu * (fWariancjaPomiaruŻyro1 + fWariancjaPomiaruŻyro2) / 4;

	//wpływ szumu żyroskopu na kwaternion
	fG[0][0] = -0.5f * fX[1];
	fG[0][1] = -0.5f * fX[2];
	fG[0][2] = -0.5f * fX[3];

	fG[1][0] =  0.5f * fX[0];
	fG[1][1] = -0.5f * fX[3];
	fG[1][2] =  0.5f * fX[2];

	fG[2][0] =  0.5f * fX[3];
	fG[2][1] =  0.5f * fX[0];
	fG[2][2] = -0.5f * fX[1];

	fG[3][0] = -0.5f * fX[2];
	fG[3][1] =  0.5f * fX[1];
	fG[3][2] =  0.5f * fX[0];

	//Pierwsze mnożenie Gg * Qg		 [Stan x Żyro] * [Żyro x Żyro] = [Stan x Żyro]
	cBłąd |= arm_mat_mult_f32(&mG, &mTempPPA, &mTempSPA);

	//transpozycja macierzy Gg [Stan x Żyro] => [Żyro x Stan]
	cBłąd |= arm_mat_trans_f32(&mG, &mTempPSA);

	//finalne mnożenie (Gg * Qg) * (Gg^T)  [Stan x Żyro] * [Stan x Żyro] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSPA, &mTempPSA, &mQ);

	//teraz szum procesu dla błędu żyro: wariancja dryftu błędu żyro * dt
	for (uint8_t n=KWATER; n<KKSTAN; n++)
		fQ[n][n] = fDeltaCzasu * fWariancjaProcesuŻyro;		//stała wariancji szumu procesu jak zmienna aby można ją było zmieniać w trakcie pracy

	//2.1 Mnożenie   F * P(n) 		[Stan x Stan] * [Stan x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mF, &mP, &mTempSSA);

	//2.2 Transpozycja F
	cBłąd |= arm_mat_trans_f32(&mF, &mTempSSB);

	//2.3 Mnożenie (F*P(n)) * (F^T)
	cBłąd |= arm_mat_mult_f32(&mTempSSA, &mTempSSB, &mTempSSC);

	//2.4 Dodaj macierz szumu Q procesu do iloczynu (F * P(n)) * (F^T) -> P
	cBłąd |= arm_mat_add_f32(&mQ, &mTempSSC, &mP);

	//uwzględnij znormalizowany kwaternion w macierzy P: wyznacz jakobian normalizacji i przelicz P = J * P * J^T
	NormalizujKwaternionP(fKwaternionNieZnormalizowany, &mP);
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja aktualizuje stan filtra na podstawie nowego pomiaru akcelerometrem 1
// Estymata_x(n) = Estymata_x(n-1) + K(n) * (z(n) - H * Estymata_x(n-1))
// gdzie macierz wzmocnienia Kalmana: K(n) = P(n-1) * H^T * (H * P(n-1) * H^T + R(n))^-1
// Następnie znajduje nową macierz kowariancji P(n) = (I - K(n) * H) * P(n-1) * (I * K(n) * H)^T + K(n) * R(n) * K(n)^T
// Parametry:
//	*fAkcel - wskaźnik na dane akcelerometru
//  *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t AktulizacjaAkcelerometrem1FiltraKalmanaKątów10X9Z(float *fAkcel, stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;
	float fModelAcc[KKPOMR];
	float fAccNormalizowany[KKPOMR];

	//sprawdź czy kwaternion jest zerem
	if (fX[0] == 0)
	{
		if ((fX[1] == 0) && (fX[2] == 0) && (fX[3] == 0))
			fX[0] = 1.0f; //napraw kwaternion
	}

	//model pomiaru akcelerometru: Ya(n) = Za - Ha(x) = Za - R(q)^T * [0 0 g]
	fModelAcc[0] = 2.0f * (fX[1] * fX[3] - fX[0] * fX[2]);
	fModelAcc[1] = 2.0f * (fX[0] * fX[1] + fX[2] * fX[3]);
	fModelAcc[2] = (fX[0] * fX[0] - fX[1] * fX[1] - fX[2] * fX[2] + fX[3] * fX[3]);

	//Normalizuj akcelerometr i od razu licz innowację
	float fNormaAcc = sqrtf(*(fAkcel+0) * *(fAkcel+0) + *(fAkcel+1) * *(fAkcel+1) + *(fAkcel+2) * *(fAkcel+2));
	if (!isfinite(fNormaAcc) || fNormaAcc < 1e-6f)
	    return BLAD_ZLE_DANE;

	for (uint8_t n=0; n<KKPOMR; n++)
	{
		fAccNormalizowany[n] = *(fAkcel+n) / fNormaAcc;
		fYa1[n] = fAccNormalizowany[n] - fModelAcc[n];		//Innowacja = znormalizowany pomiar - model
		dane->stKalmanKąta.fYa1[n] = fYa1[n];
	}

	//Macierz obserwacji Ha  [Pomiar x STAN]
	fHa1[0][0] = -2.0f * fX[2];		//-2qy
	fHa1[0][1] =  2.0f * fX[3];		// 2qz
	fHa1[0][2] = -2.0f * fX[0];		//-2qw
	fHa1[0][3] =  2.0f * fX[1];		// 2qx

	fHa1[1][0] =  2.0f * fX[1];		// 2qx
	fHa1[1][1] =  2.0f * fX[0];		// 2qw
	fHa1[1][2] =  2.0f * fX[3];		// 2qz
	fHa1[1][3] =  2.0f * fX[2];		// 2qy

	fHa1[2][0] =  2.0f * fX[0];		// 2qw
	fHa1[2][1] = -2.0f * fX[1];		//-2wx
	fHa1[2][2] = -2.0f * fX[2];		//-2qy
	fHa1[2][3] =  2.0f * fX[3];		// 2qz

	//liczę współczynnik wzmocnienia Kalmana: mK,

	//najpierw transponowane H -> mTempSPA	 [Pomiar x Stan] -> [Stan x Pomiar]
	cBłąd |= arm_mat_trans_f32(&mHa1, &mTempSPA);

	// P(n-1) * (H^T) -> mPH				[Stan x Stan] * [Stan x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mP, &mTempSPA, &mPH);

	//H * (P(n-1)*H^T) -> mTempPPA			[Pomiar x Stan] * [Stan x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mHa1, &mPH, &mTempPPA);

	//(H*P(n-1)*H^T) + R(n) -> mTempPPB	[Pomiar x Pomiar] + [Pomiar x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_add_f32(&mTempPPA, &mRa1, &mTempPPB);

	//inwersja powyższego: (H*P(n-1)*H^T+R(n))^-1 -> mTempPPA	[Pomiar x Pomiar] -> [Pomiar x Pomiar]
	cBłąd |= arm_mat_inverse_f32(&mTempPPB, &mTempPPA);

	//finalne mnożenie: (P(n-1)*H^T) * ((H*P(n-1)*H^T+R(n))^-1) -> mK	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mPH, &mTempPPA, &mKa1);

	//dla odpowiednio dużych prędkosci kątowych nie licz biasu aby błędy nie przesiąkały do niego
	if (fNormaOmega > MAX_OMEGA)
	{
		for (uint8_t i = 4; i < KKSTAN; i++)
		{
			for (uint8_t j = 0; j < KKPOMR; j++)
				fKa1[i][j] = 0.0f;
		}
	}
	for (uint8_t n=0; n<KKPOMR; n++)
		dane->stKalmanKąta.fKa1[n] = fKa1[n][n];

	//Estymata_x(n) = Estymata_x(n-1) + K(n) * y(n)
	//mnożenie przez K: K(n) *  y(n)		[Stan x Pomiar] * [Pomiar] = [Stan]
	cBłąd |= arm_mat_mult_f32(&mKa1, &mYa1, &mTempS1A);

	//dodanie poprzedniej estymaty: Estymata_x(n-1) + K(n)*(z(n)-H*X(n-1))	[Stan] + [Stan] = [Stan]
	cBłąd |= arm_mat_add_f32(&mX, &mTempS1A, &mTempS1B);

	//zachowaj nieznormalizowany kwaternion
	for (uint8_t n=0; n<KWATER; n++)
		fKwaternionNieZnormalizowany[n] = fTempS1B[n];

	//normalizacja kwaternionu
	cBłąd |= NormalizujWektor(fTempS1B, fTempS1A, KWATER);

	//przepisanie estymaty kwaternionu do wektora stanu
	for (uint8_t n=0; n<KWATER; n++)
		fX[n] = fTempS1A[n];

	//przepisanie estymaty błędu do wektora stanu
	for (uint8_t n=KWATER; n<KKSTAN; n++)
		fX[n] = fTempS1B[n];

	//teraz liczę macierz wariancji i kowariancji, zaczynam od  K(n) * H -> mTempSSA	 [Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mKa1, &mHa1, &mTempSSA);

	//odejmowanie (I - K(n) * H) -> mTempSSB
	cBłąd |= arm_mat_sub_f32(&mI, &mTempSSA, &mTempSSB);

	//mnożenie (I-K(n)*H) * P(n-1) -> mTempSSA 	[Stan x Stan] * [Stan x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSSB, &mP, &mTempSSA);

	//transpozycja: (I-K(n)*H)^T-> mTempSSC
	cBłąd |= arm_mat_trans_f32(&mTempSSB, &mTempSSC);

	//mnożenie: (I-K(n)*H)*P(n-1) * (I-K(n)*H)^T
	cBłąd |= arm_mat_mult_f32(&mTempSSA, &mTempSSC, &mTempSSB);

	//mnożenie 	K(n) * R(n)  -> mTempSPA  	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mKa1, &mRa1, &mTempSPA);

	//transpozycja K(n)^T -> mTempPSA  		[Stan x Pomiar] -> [Pomiar x Stan]
	cBłąd |= arm_mat_trans_f32(&mKa1, &mTempPSA);

	//mnożenie 	(K(n)*R(n)) * (K(n)^T) 	 	[Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSPA, &mTempPSA, &mTempSSA);

	//finalne sumowanie ((I-K(n)*H)*P(n-1)*(I*K(n)*H)^T) + (K(n)*R(n)*K(n)^T) -> P(n)
	cBłąd |= arm_mat_add_f32(&mTempSSB, &mTempSSA, &mP);

	//uwzględnij znormalizowany kwaternion w macierzy P: wyznacz jakobian normalizacji i przelicz P = J * P * J^T
	NormalizujKwaternionP(fKwaternionNieZnormalizowany, &mP);
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja aktualizuje stan filtra na podstawie nowego pomiaru akcelerometrem 2
// Estymata_x(n) = Estymata_x(n-1) + K(n) * (z(n) - H * Estymata_x(n-1))
// gdzie macierz wzmocnienia Kalmana: K(n) = P(n-1) * H^T * (H * P(n-1) * H^T + R(n))^-1
// Następnie znajduje nową macierz kowariancji P(n) = (I - K(n) * H) * P(n-1) * (I * K(n) * H)^T + K(n) * R(n) * K(n)^T
// Parametry:
//	*fAkcel - wskaźnik na dane akcelerometru
//  *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t AktulizacjaAkcelerometrem2FiltraKalmanaKątów10X9Z(float *fAkcel, stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;
	float fModelAcc[KKPOMR];
	float fAccNormalizowany[KKPOMR];

	//sprawdź czy kwaternion jest zerem
	if (fX[0] == 0)
	{
		if ((fX[1] == 0) && (fX[2] == 0) && (fX[3] == 0))
			fX[0] = 1.0f; //napraw kwaternion
	}

	//model pomiaru akcelerometru: Ya(n) = Za - Ha(x) = Za - R(q)^T * [0 0 g]
	fModelAcc[0] = 2.0f * (fX[1] * fX[3] - fX[0] * fX[2]);
	fModelAcc[1] = 2.0f * (fX[0] * fX[1] + fX[2] * fX[3]);
	fModelAcc[2] = (fX[0] * fX[0] - fX[1] * fX[1] - fX[2] * fX[2] + fX[3] * fX[3]);

	//Normalizuj akcelerometr i od razu licz innowację
	float fNormaAcc = sqrtf(*(fAkcel+0) * *(fAkcel+0) + *(fAkcel+1) * *(fAkcel+1) + *(fAkcel+2) * *(fAkcel+2));
	if (!isfinite(fNormaAcc) || fNormaAcc < 1e-6f)
	    return BLAD_ZLE_DANE;

	for (uint8_t n=0; n<KKPOMR; n++)
	{
		fAccNormalizowany[n] = *(fAkcel+n) / fNormaAcc;
		fYa2[n] = fAccNormalizowany[n] - fModelAcc[n];		//Innowacja = znormalizowany pomiar - model
		dane->stKalmanKąta.fYa2[n] = fYa2[n];
	}

	//Macierz obserwacji Ha  [Pomiar x STAN]
	fHa2[0][0] = -2.0f * fX[2];		//-2qy
	fHa2[0][1] =  2.0f * fX[3];		// 2qz
	fHa2[0][2] = -2.0f * fX[0];		//-2qw
	fHa2[0][3] =  2.0f * fX[1];		// 2qx

	fHa2[1][0] =  2.0f * fX[1];		// 2qx
	fHa2[1][1] =  2.0f * fX[0];		// 2qw
	fHa2[1][2] =  2.0f * fX[3];		// 2qz
	fHa2[1][3] =  2.0f * fX[2];		// 2qy

	fHa2[2][0] =  2.0f * fX[0];		// 2qw
	fHa2[2][1] = -2.0f * fX[1];		//-2wx
	fHa2[2][2] = -2.0f * fX[2];		//-2qy
	fHa2[2][3] =  2.0f * fX[3];		// 2qz

	//liczę współczynnik wzmocnienia Kalmana: mK,

	//najpierw transponowane H -> mTempSPA	 [Pomiar x Stan] -> [Stan x Pomiar]
	cBłąd |= arm_mat_trans_f32(&mHa2, &mTempSPA);

	// P(n-1) * (H^T) -> mPH				[Stan x Stan] * [Stan x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mP, &mTempSPA, &mPH);

	//H * (P(n-1)*H^T) -> mTempPPA			[Pomiar x Stan] * [Stan x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mHa2, &mPH, &mTempPPA);

	//(H*P(n-1)*H^T) + R(n) -> mTempPPB	[Pomiar x Pomiar] + [Pomiar x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_add_f32(&mTempPPA, &mRa2, &mTempPPB);

	//inwersja powyższego: (H*P(n-1)*H^T+R(n))^-1 -> mTempPPA	[Pomiar x Pomiar] -> [Pomiar x Pomiar]
	cBłąd |= arm_mat_inverse_f32(&mTempPPB, &mTempPPA);

	//finalne mnożenie: (P(n-1)*H^T) * ((H*P(n-1)*H^T+R(n))^-1) -> mK	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mPH, &mTempPPA, &mKa2);

	//dla odpowiednio dużych prędkosci kątowych nie licz biasu aby błędy nie przesiąkały do niego
	if (fNormaOmega > MAX_OMEGA)
	{
		for (uint8_t i = 4; i < KKSTAN; i++)
		{
			for (uint8_t j = 0; j < KKPOMR; j++)
				fKa2[i][j] = 0.0f;
		}
	}
	for (uint8_t n=0; n<KKPOMR; n++)
		dane->stKalmanKąta.fKa2[n] = fKa2[n][n];

	//Estymata_x(n) = Estymata_x(n-1) + K(n) * y(n)
	//mnożenie przez K: K(n) *  y(n)		[Stan x Pomiar] * [Pomiar] = [Stan]
	cBłąd |= arm_mat_mult_f32(&mKa2, &mYa2, &mTempS1A);

	//dodanie poprzedniej estymaty: Estymata_x(n-1) + K(n)*(z(n)-H*X(n-1))	[Stan] + [Stan] = [Stan]
	cBłąd |= arm_mat_add_f32(&mX, &mTempS1A, &mTempS1B);

	//zachowaj nieznormalizowany kwaternion
	for (uint8_t n=0; n<KWATER; n++)
		fKwaternionNieZnormalizowany[n] = fTempS1B[n];

	//normalizacja kwaternionu
	cBłąd |= NormalizujWektor(fTempS1B, fTempS1A, KWATER);

	//przepisanie estymaty kwaternionu do wektora stanu
	for (uint8_t n=0; n<KWATER; n++)
		fX[n] = fTempS1A[n];

	//przepisanie estymaty błędu do wektora stanu
	for (uint8_t n=KWATER; n<KKSTAN; n++)
		fX[n] = fTempS1B[n];

	//teraz liczę macierz wariancji i kowariancji, zaczynam od  K(n) * H -> mTempSSA	 [Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mKa2, &mHa2, &mTempSSA);

	//odejmowanie (I - K(n) * H) -> mTempSSB
	cBłąd |= arm_mat_sub_f32(&mI, &mTempSSA, &mTempSSB);

	//mnożenie (I-K(n)*H) * P(n-1) -> mTempSSA 	[Stan x Stan] * [Stan x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSSB, &mP, &mTempSSA);

	//transpozycja: (I-K(n)*H)^T-> mTempSSC
	cBłąd |= arm_mat_trans_f32(&mTempSSB, &mTempSSC);

	//mnożenie: (I-K(n)*H)*P(n-1) * (I-K(n)*H)^T
	cBłąd |= arm_mat_mult_f32(&mTempSSA, &mTempSSC, &mTempSSB);

	//mnożenie 	K(n) * R(n)  -> mTempSPA  	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mKa2, &mRa2, &mTempSPA);

	//transpozycja K(n)^T -> mTempPSA  		[Stan x Pomiar] -> [Pomiar x Stan]
	cBłąd |= arm_mat_trans_f32(&mKa2, &mTempPSA);

	//mnożenie 	(K(n)*R(n)) * (K(n)^T) 	 	[Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSPA, &mTempPSA, &mTempSSA);

	//finalne sumowanie ((I-K(n)*H)*P(n-1)*(I*K(n)*H)^T) + (K(n)*R(n)*K(n)^T) -> P(n)
	cBłąd |= arm_mat_add_f32(&mTempSSB, &mTempSSA, &mP);

	//uwzględnij znormalizowany kwaternion w macierzy P: wyznacz jakobian normalizacji i przelicz P = J * P * J^T
	NormalizujKwaternionP(fKwaternionNieZnormalizowany, &mP);
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja aktualizuje stan filtra na podstawie nowego pomiaru wektora magnetycznego 1
// Estymata_x(n) = Estymata_x(n-1) + K(n) * (z(n) - H * Estymata_x(n-1))
// gdzie macierz wzmocnienia Kalmana: K(n) = P(n-1) * H^T * (H * P(n-1) * H^T + R(n))^-1
// Następnie znajduje nową macierz kowariancji P(n) = (I - K(n) * H) * P(n-1) * (I * K(n) * H)^T + K(n) * R(n) * K(n)^T
// Parametry:
//	*fMagne - wskaźnik składowe magnetometru
//  *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t AktulizacjaMagnetometrem1FiltraKalmanaKątów10X9Z(float *fMagne, stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;
	float fModelMag[KKPOMR];
	float fMagNormalizowany[KKPOMR];

	//model magnetyczny
	//hx = mx(1 − 2qy^2​ − 2qz^2​) + my ​2(qx​qy ​+ qw​qz​) + mz​ 2(qx​qz ​− qw​qy​)
	fModelMag[0] = fRefMagX * (1.0f - (2 * fX[2] * fX[2]) - (2 * fX[3] * fX[3])) + fRefMagY * 2 * (fX[1] * fX[2] + fX[0] * fX[3]) + fRefMagZ * 2 * (fX[1] * fX[3] - fX[0] * fX[2]);

	//hy ​ =mx ​2(qx​qy ​− qw​qz​) + my​(1 − 2qx^2 ​− 2qz^2​) + mz​2(qy​qz ​+ qw​qx​)
	fModelMag[1] = fRefMagX * 2 * (fX[1] * fX[2] - fX[0] * fX[3]) + fRefMagY * (1.0f - (2 * fX[1] * fX[1]) - (2 * fX[3] * fX[3])) + fRefMagZ * 2 * (fX[2] * fX[3] + fX[0] * fX[1]);

	//hz = mx​ 2(qx​qz ​+ qw​qy​) + my ​2(qy​qz ​− qw​qx​) + mz​(1 − 2qx^2​ − 2qy^2​)
	fModelMag[2] = fRefMagX * 2 * (fX[1] * fX[3] + fX[0] * fX[2]) + fRefMagY * 2 * (fX[2] * fX[3] - fX[0] * fX[1]) + fRefMagZ * (1.0f - (2 * fX[1] * fX[1]) - (2 * fX[2] * fX[2]));

	//Normalizacja wektora magnetycznego i innowacja
	float fNormaMag = sqrtf(*(fMagne+0) * *(fMagne+0) + *(fMagne+1) * *(fMagne+1) + *(fMagne+2) * *(fMagne+2));
	if (!isfinite(fNormaMag) || fNormaMag < 1e-6f)
	    return BLAD_ZLE_DANE;
	for (uint8_t n=0; n<KKPOMR; n++)
	{
		fMagNormalizowany[n] = *(fMagne+n) / fNormaMag;
		fYm1[n] = fMagNormalizowany[n] - fModelMag[n];	//Innowacja: y = z - h
		dane->stKalmanKąta.fYm1[n] = fYm1[n];
	}

	//Macierz obserwacji Ha  [Pomiar x Stan]
	// Wiersz 0: pochodne hx
	fHm1[0][0] =  2.0f * (fRefMagY * fX[3] - fRefMagZ * fX[2]);
	fHm1[0][1] =  2.0f * (fRefMagY * fX[2] + fRefMagZ * fX[3]);
	fHm1[0][2] = -4.0f *  fRefMagX * fX[2] + 2.0f * fRefMagY * fX[1] - 2.0f * fRefMagZ * fX[0];
	fHm1[0][3] = -4.0f *  fRefMagX * fX[3] + 2.0f * fRefMagY * fX[0] + 2.0f * fRefMagZ * fX[1];

	// Wiersz 1: pochodne hy
	fHm1[1][0] = -2.0f *  fRefMagX * fX[3] + 2.0f * fRefMagZ * fX[1];
	fHm1[1][1] =  2.0f *  fRefMagX * fX[2] - 4.0f * fRefMagY * fX[1] + 2.0f * fRefMagZ * fX[0];
	fHm1[1][2] =  2.0f *  fRefMagX * fX[1] + 2.0f * fRefMagZ * fX[3];
	fHm1[1][3] = -2.0f *  fRefMagX * fX[0] - 4.0f * fRefMagY * fX[3] + 2.0f * fRefMagZ * fX[2];

	// Wiersz 2: pochodne hz
	fHm1[2][0] =  2.0f *  fRefMagX * fX[2] - 2.0f * fRefMagY * fX[1];
	fHm1[2][1] =  2.0f *  fRefMagX * fX[3] - 2.0f * fRefMagY * fX[0] - 4.0f * fRefMagZ * fX[1];
	fHm1[2][2] =  2.0f *  fRefMagX * fX[0] + 2.0f * fRefMagY * fX[3] - 4.0f * fRefMagZ * fX[2];
	fHm1[2][3] =  2.0f *  fRefMagX * fX[1] + 2.0f * fRefMagY * fX[2];

	//liczę współczynnik wzmocnienia Kalmana: mK,
	//najpierw transponowane H -> mTempSPA	 [Pomiar x Stan] -> [Stan x Pomiar]
	cBłąd |= arm_mat_trans_f32(&mHm1, &mTempSPA);

	// P(n-1) * (H^T) -> mPH				[Stan x Stan] * [Stan x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mP, &mTempSPA, &mPH);

	//H * (P(n-1)*H^T) -> fTempPPcA			[Pomiar x Stan] * [Stan x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mHm1, &mPH, &mTempPPA);

	//(H*P(n-1)*H^T) + R(n) -> mTempPPB	[Pomiar x Pomiar] + [Pomiar x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_add_f32(&mTempPPA, &mRm1, &mTempPPB);

	//inwersja powyższego: (H*P(n-1)*H^T+R(n))^-1 -> mTempPPA	[Pomiar x Pomiar] -> [Pomiar x Pomiar]
	cBłąd |= arm_mat_inverse_f32(&mTempPPB, &mTempPPA);

	//finalne mnożenie: (P(n-1)*H^T) * ((H*P(n-1)*H^T+R(n))^-1) -> mK	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mPH, &mTempPPA, &mKm1);

	//dla odpowiednio dużych prędkosci kątowych nie licz biasu aby błędy nie przesiąkały do niego
	if (fNormaOmega > MAX_OMEGA)
	{
		for (uint8_t i = 4; i < KKSTAN; i++)
		{
			for (uint8_t j = 0; j < KKPOMR; j++)
				fKm1[i][j] = 0.0f;
		}
	}
	for (uint8_t n=0; n<KKPOMR; n++)
		dane->stKalmanKąta.fKm1[n] = fKm1[n][n];

	//Estymata_x(n) = Estymata_x(n-1) + K(n) * y(n)
	//mnożenie przez K: K(n) *  y(n)		[Stan x Pomiar] * [Pomiar] = [Stan]
	cBłąd |= arm_mat_mult_f32(&mKm1, &mYm1, &mTempS1A);

	//dodanie poprzedniej estymaty: Estymata_x(n-1) + K(n)*(z(n)-H*X(n-1))	[Stan] + [Stan] = [Stan]
	cBłąd |= arm_mat_add_f32(&mX, &mTempS1A, &mTempS1B);

	//zachowaj nieznormalizowany kwaternion
	for (uint8_t n=0; n<KWATER; n++)
		fKwaternionNieZnormalizowany[n] = fTempS1B[n];

	//normalizacja kwaternionu
	cBłąd |= NormalizujWektor(fTempS1B, fTempS1A, KWATER);

	//przepisanie estymaty kwaternionu do wektora stanu
	for (uint8_t n=0; n<KWATER; n++)
		fX[n] = fTempS1A[n];

	//przepisanie estymaty błędu do wektora stanu
	for (uint8_t n=KWATER; n<KKSTAN; n++)
		fX[n] = fTempS1B[n];

	//teraz liczę macierz wariancji i kowariancji, zaczynam od  K(n) * H -> mTempSSA	 [Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mKm1, &mHm1, &mTempSSA);

	//odejmowanie (I - K(n) * H) -> mTempSSB
	cBłąd |= arm_mat_sub_f32(&mI, &mTempSSA, &mTempSSB);

	//mnożenie (I-K(n)*H) * P(n-1) -> mTempSSA 	[Stan x Stan] * [Stan x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSSB, &mP, &mTempSSA);

	//transpozycja: (I-K(n)*H)^T-> mTempSSC
	cBłąd |= arm_mat_trans_f32(&mTempSSB, &mTempSSC);

	//mnożenie: (I-K(n)*H)*P(n-1) * (I-K(n)*H)^T
	cBłąd |= arm_mat_mult_f32(&mTempSSA, &mTempSSC, &mTempSSB);

	//mnożenie 	K(n) * R(n)  -> mTempSPA  	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mKm1, &mRm1, &mTempSPA);

	//transpozycja K(n)^T -> mTempPSA  		[Stan x Pomiar] -> [Pomiar x Stan]
	cBłąd |= arm_mat_trans_f32(&mKm1, &mTempPSA);

	//mnożenie 	(K(n)*R(n)) * (K(n)^T) 	 	[Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSPA, &mTempPSA, &mTempSSA);

	//finalne sumowanie ((I-K(n)*H)*P(n-1)*(I*K(n)*H)^T) + (K(n)*R(n)*K(n)^T) -> P(n)
	cBłąd |= arm_mat_add_f32(&mTempSSB, &mTempSSA, &mP);

	//uwzględnij znormalizowany kwaternion w macierzy P: wyznacz jakobian normalizacji i przelicz P = J * P * J^T
	NormalizujKwaternionP(fKwaternionNieZnormalizowany, &mP);
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja aktualizuje stan filtra na podstawie nowego pomiaru wektora magnetycznego 2
// Estymata_x(n) = Estymata_x(n-1) + K(n) * (z(n) - H * Estymata_x(n-1))
// gdzie macierz wzmocnienia Kalmana: K(n) = P(n-1) * H^T * (H * P(n-1) * H^T + R(n))^-1
// Następnie znajduje nową macierz kowariancji P(n) = (I - K(n) * H) * P(n-1) * (I * K(n) * H)^T + K(n) * R(n) * K(n)^T
// Parametry:
//	*fMagne - wskaźnik składowe magnetometru
//  *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t AktulizacjaMagnetometrem2FiltraKalmanaKątów10X9Z(float *fMagne, stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;
	float fModelMag[KKPOMR];
	float fMagNormalizowany[KKPOMR];

	//model magnetyczny
	//hx = mx(1 − 2qy^2​ − 2qz^2​) + my ​2(qx​qy ​+ qw​qz​) + mz​ 2(qx​qz ​− qw​qy​)
	fModelMag[0] = fRefMagX * (1.0f - (2 * fX[2] * fX[2]) - (2 * fX[3] * fX[3])) + fRefMagY * 2 * (fX[1] * fX[2] + fX[0] * fX[3]) + fRefMagZ * 2 * (fX[1] * fX[3] - fX[0] * fX[2]);

	//hy ​ =mx ​2(qx​qy ​− qw​qz​) + my​(1 − 2qx^2 ​− 2qz^2​) + mz​2(qy​qz ​+ qw​qx​)
	fModelMag[1] = fRefMagX * 2 * (fX[1] * fX[2] - fX[0] * fX[3]) + fRefMagY * (1.0f - (2 * fX[1] * fX[1]) - (2 * fX[3] * fX[3])) + fRefMagZ * 2 * (fX[2] * fX[3] + fX[0] * fX[1]);

	//hz = mx​ 2(qx​qz ​+ qw​qy​) + my ​2(qy​qz ​− qw​qx​) + mz​(1 − 2qx^2​ − 2qy^2​)
	fModelMag[2] = fRefMagX * 2 * (fX[1] * fX[3] + fX[0] * fX[2]) + fRefMagY * 2 * (fX[2] * fX[3] - fX[0] * fX[1]) + fRefMagZ * (1.0f - (2 * fX[1] * fX[1]) - (2 * fX[2] * fX[2]));

	//Normalizacja wektora magnetycznego i innowacja
	float fNormaMag = sqrtf(*(fMagne+0) * *(fMagne+0) + *(fMagne+1) * *(fMagne+1) + *(fMagne+2) * *(fMagne+2));
	if (!isfinite(fNormaMag) || fNormaMag < 1e-6f)
	    return BLAD_ZLE_DANE;
	for (uint8_t n=0; n<KKPOMR; n++)
	{
		fMagNormalizowany[n] = *(fMagne+n) / fNormaMag;
		fYm2[n] = fMagNormalizowany[n] - fModelMag[n];	//Innowacja: y = z - h
		dane->stKalmanKąta.fYm2[n] = fYm2[n];
	}

	//Macierz obserwacji Ha  [Pomiar x Stan]
	// Wiersz 0: pochodne hx
	fHm2[0][0] =  2.0f * (fRefMagY * fX[3] - fRefMagZ * fX[2]);
	fHm2[0][1] =  2.0f * (fRefMagY * fX[2] + fRefMagZ * fX[3]);
	fHm2[0][2] = -4.0f *  fRefMagX * fX[2] + 2.0f * fRefMagY * fX[1] - 2.0f * fRefMagZ * fX[0];
	fHm2[0][3] = -4.0f *  fRefMagX * fX[3] + 2.0f * fRefMagY * fX[0] + 2.0f * fRefMagZ * fX[1];

	// Wiersz 1: pochodne hy
	fHm2[1][0] = -2.0f *  fRefMagX * fX[3] + 2.0f * fRefMagZ * fX[1];
	fHm2[1][1] =  2.0f *  fRefMagX * fX[2] - 4.0f * fRefMagY * fX[1] + 2.0f * fRefMagZ * fX[0];
	fHm2[1][2] =  2.0f *  fRefMagX * fX[1] + 2.0f * fRefMagZ * fX[3];
	fHm2[1][3] = -2.0f *  fRefMagX * fX[0] - 4.0f * fRefMagY * fX[3] + 2.0f * fRefMagZ * fX[2];

	// Wiersz 2: pochodne hz
	fHm2[2][0] =  2.0f *  fRefMagX * fX[2] - 2.0f * fRefMagY * fX[1];
	fHm2[2][1] =  2.0f *  fRefMagX * fX[3] - 2.0f * fRefMagY * fX[0] - 4.0f * fRefMagZ * fX[1];
	fHm2[2][2] =  2.0f *  fRefMagX * fX[0] + 2.0f * fRefMagY * fX[3] - 4.0f * fRefMagZ * fX[2];
	fHm2[2][3] =  2.0f *  fRefMagX * fX[1] + 2.0f * fRefMagY * fX[2];

	//liczę współczynnik wzmocnienia Kalmana: mK,
	//najpierw transponowane H -> mTempSPA	 [Pomiar x Stan] -> [Stan x Pomiar]
	cBłąd |= arm_mat_trans_f32(&mHm2, &mTempSPA);

	// P(n-1) * (H^T) -> mPH				[Stan x Stan] * [Stan x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mP, &mTempSPA, &mPH);

	//H * (P(n-1)*H^T) -> fTempPPcA			[Pomiar x Stan] * [Stan x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mHm2, &mPH, &mTempPPA);

	//(H*P(n-1)*H^T) + R(n) -> mTempPPB	[Pomiar x Pomiar] + [Pomiar x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_add_f32(&mTempPPA, &mRm2, &mTempPPB);

	//inwersja powyższego: (H*P(n-1)*H^T+R(n))^-1 -> mTempPPA	[Pomiar x Pomiar] -> [Pomiar x Pomiar]
	cBłąd |= arm_mat_inverse_f32(&mTempPPB, &mTempPPA);

	//finalne mnożenie: (P(n-1)*H^T) * ((H*P(n-1)*H^T+R(n))^-1) -> mK	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mPH, &mTempPPA, &mKm2);

	//dla odpowiednio dużych prędkosci kątowych nie licz biasu aby błędy nie przesiąkały do niego
	if (fNormaOmega > MAX_OMEGA)
	{
		for (uint8_t i = 4; i < KKSTAN; i++)
		{
			for (uint8_t j = 0; j < KKPOMR; j++)
				fKm2[i][j] = 0.0f;
		}
	}
	for (uint8_t n=0; n<KKPOMR; n++)
		dane->stKalmanKąta.fKm2[n] = fKm2[n][n];

	//Estymata_x(n) = Estymata_x(n-1) + K(n) * y(n)
	//mnożenie przez K: K(n) *  y(n)		[Stan x Pomiar] * [Pomiar] = [Stan]
	cBłąd |= arm_mat_mult_f32(&mKm2, &mYm2, &mTempS1A);

	//dodanie poprzedniej estymaty: Estymata_x(n-1) + K(n)*(z(n)-H*X(n-1))	[Stan] + [Stan] = [Stan]
	cBłąd |= arm_mat_add_f32(&mX, &mTempS1A, &mTempS1B);

	//zachowaj nieznormalizowany kwaternion
	for (uint8_t n=0; n<KWATER; n++)
		fKwaternionNieZnormalizowany[n] = fTempS1B[n];

	//normalizacja kwaternionu
	cBłąd |= NormalizujWektor(fTempS1B, fTempS1A, KWATER);

	//przepisanie estymaty kwaternionu do wektora stanu
	for (uint8_t n=0; n<KWATER; n++)
		fX[n] = fTempS1A[n];

	//przepisanie estymaty błędu do wektora stanu
	for (uint8_t n=KWATER; n<KKSTAN; n++)
		fX[n] = fTempS1B[n];

	//teraz liczę macierz wariancji i kowariancji, zaczynam od  K(n) * H -> mTempSSA	 [Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mKm2, &mHm2, &mTempSSA);

	//odejmowanie (I - K(n) * H) -> mTempSSB
	cBłąd |= arm_mat_sub_f32(&mI, &mTempSSA, &mTempSSB);

	//mnożenie (I-K(n)*H) * P(n-1) -> mTempSSA 	[Stan x Stan] * [Stan x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSSB, &mP, &mTempSSA);

	//transpozycja: (I-K(n)*H)^T-> mTempSSC
	cBłąd |= arm_mat_trans_f32(&mTempSSB, &mTempSSC);

	//mnożenie: (I-K(n)*H)*P(n-1) * (I-K(n)*H)^T
	cBłąd |= arm_mat_mult_f32(&mTempSSA, &mTempSSC, &mTempSSB);

	//mnożenie 	K(n) * R(n)  -> mTempSPA  	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mKm2, &mRm2, &mTempSPA);

	//transpozycja K(n)^T -> mTempPSA  		[Stan x Pomiar] -> [Pomiar x Stan]
	cBłąd |= arm_mat_trans_f32(&mKm2, &mTempPSA);

	//mnożenie 	(K(n)*R(n)) * (K(n)^T) 	 	[Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSPA, &mTempPSA, &mTempSSA);

	//finalne sumowanie ((I-K(n)*H)*P(n-1)*(I*K(n)*H)^T) + (K(n)*R(n)*K(n)^T) -> P(n)
	cBłąd |= arm_mat_add_f32(&mTempSSB, &mTempSSA, &mP);

	//uwzględnij znormalizowany kwaternion w macierzy P: wyznacz jakobian normalizacji i przelicz P = J * P * J^T
	NormalizujKwaternionP(fKwaternionNieZnormalizowany, &mP);
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja aktualizuje stan filtra na podstawie nowego pomiaru wektora magnetycznego 3
// Estymata_x(n) = Estymata_x(n-1) + K(n) * (z(n) - H * Estymata_x(n-1))
// gdzie macierz wzmocnienia Kalmana: K(n) = P(n-1) * H^T * (H * P(n-1) * H^T + R(n))^-1
// Następnie znajduje nową macierz kowariancji P(n) = (I - K(n) * H) * P(n-1) * (I * K(n) * H)^T + K(n) * R(n) * K(n)^T
// Parametry:
//	*fMagne - wskaźnik składowe magnetometru
//  *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t AktulizacjaMagnetometrem3FiltraKalmanaKątów10X9Z(float *fMagne, stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;
	float fModelMag[KKPOMR];
	float fMagNormalizowany[KKPOMR];

	//model magnetyczny
	//hx = mx(1 − 2qy^2​ − 2qz^2​) + my ​2(qx​qy ​+ qw​qz​) + mz​ 2(qx​qz ​− qw​qy​)
	fModelMag[0] = fRefMagX * (1.0f - (2 * fX[2] * fX[2]) - (2 * fX[3] * fX[3])) + fRefMagY * 2 * (fX[1] * fX[2] + fX[0] * fX[3]) + fRefMagZ * 2 * (fX[1] * fX[3] - fX[0] * fX[2]);

	//hy ​ =mx ​2(qx​qy ​− qw​qz​) + my​(1 − 2qx^2 ​− 2qz^2​) + mz​2(qy​qz ​+ qw​qx​)
	fModelMag[1] = fRefMagX * 2 * (fX[1] * fX[2] - fX[0] * fX[3]) + fRefMagY * (1.0f - (2 * fX[1] * fX[1]) - (2 * fX[3] * fX[3])) + fRefMagZ * 2 * (fX[2] * fX[3] + fX[0] * fX[1]);

	//hz = mx​ 2(qx​qz ​+ qw​qy​) + my ​2(qy​qz ​− qw​qx​) + mz​(1 − 2qx^2​ − 2qy^2​)
	fModelMag[2] = fRefMagX * 2 * (fX[1] * fX[3] + fX[0] * fX[2]) + fRefMagY * 2 * (fX[2] * fX[3] - fX[0] * fX[1]) + fRefMagZ * (1.0f - (2 * fX[1] * fX[1]) - (2 * fX[2] * fX[2]));

	//Normalizacja wektora magnetycznego i innowacja
	float fNormaMag = sqrtf(*(fMagne+0) * *(fMagne+0) + *(fMagne+1) * *(fMagne+1) + *(fMagne+2) * *(fMagne+2));
	if (!isfinite(fNormaMag) || fNormaMag < 1e-6f)
	    return BLAD_ZLE_DANE;
	for (uint8_t n=0; n<KKPOMR; n++)
	{
		fMagNormalizowany[n] = *(fMagne+n) / fNormaMag;
		fYm3[n] = fMagNormalizowany[n] - fModelMag[n];	//Innowacja: y = z - h
		dane->stKalmanKąta.fYm3[n] = fYm3[n];
	}

	//Macierz obserwacji Ha  [Pomiar x Stan]
	// Wiersz 0: pochodne hx
	fHm3[0][0] =  2.0f * (fRefMagY * fX[3] - fRefMagZ * fX[2]);
	fHm3[0][1] =  2.0f * (fRefMagY * fX[2] + fRefMagZ * fX[3]);
	fHm3[0][2] = -4.0f *  fRefMagX * fX[2] + 2.0f * fRefMagY * fX[1] - 2.0f * fRefMagZ * fX[0];
	fHm3[0][3] = -4.0f *  fRefMagX * fX[3] + 2.0f * fRefMagY * fX[0] + 2.0f * fRefMagZ * fX[1];

	// Wiersz 1: pochodne hy
	fHm3[1][0] = -2.0f *  fRefMagX * fX[3] + 2.0f * fRefMagZ * fX[1];
	fHm3[1][1] =  2.0f *  fRefMagX * fX[2] - 4.0f * fRefMagY * fX[1] + 2.0f * fRefMagZ * fX[0];
	fHm3[1][2] =  2.0f *  fRefMagX * fX[1] + 2.0f * fRefMagZ * fX[3];
	fHm3[1][3] = -2.0f *  fRefMagX * fX[0] - 4.0f * fRefMagY * fX[3] + 2.0f * fRefMagZ * fX[2];

	// Wiersz 2: pochodne hz
	fHm3[2][0] =  2.0f *  fRefMagX * fX[2] - 2.0f * fRefMagY * fX[1];
	fHm3[2][1] =  2.0f *  fRefMagX * fX[3] - 2.0f * fRefMagY * fX[0] - 4.0f * fRefMagZ * fX[1];
	fHm3[2][2] =  2.0f *  fRefMagX * fX[0] + 2.0f * fRefMagY * fX[3] - 4.0f * fRefMagZ * fX[2];
	fHm3[2][3] =  2.0f *  fRefMagX * fX[1] + 2.0f * fRefMagY * fX[2];

	//liczę współczynnik wzmocnienia Kalmana: mK,
	//najpierw transponowane H -> mTempSPA	 [Pomiar x Stan] -> [Stan x Pomiar]
	cBłąd |= arm_mat_trans_f32(&mHm3, &mTempSPA);

	// P(n-1) * (H^T) -> mPH				[Stan x Stan] * [Stan x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mP, &mTempSPA, &mPH);

	//H * (P(n-1)*H^T) -> fTempPPcA			[Pomiar x Stan] * [Stan x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mHm3, &mPH, &mTempPPA);

	//(H*P(n-1)*H^T) + R(n) -> mTempPPB	[Pomiar x Pomiar] + [Pomiar x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_add_f32(&mTempPPA, &mRm3, &mTempPPB);

	//inwersja powyższego: (H*P(n-1)*H^T+R(n))^-1 -> mTempPPA	[Pomiar x Pomiar] -> [Pomiar x Pomiar]
	cBłąd |= arm_mat_inverse_f32(&mTempPPB, &mTempPPA);

	//finalne mnożenie: (P(n-1)*H^T) * ((H*P(n-1)*H^T+R(n))^-1) -> mK	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mPH, &mTempPPA, &mKm3);

	//dla odpowiednio dużych prędkosci kątowych nie licz biasu aby błędy nie przesiąkały do niego
	if (fNormaOmega > MAX_OMEGA)
	{
		for (uint8_t i = 4; i < KKSTAN; i++)
		{
			for (uint8_t j = 0; j < KKPOMR; j++)
				fKm3[i][j] = 0.0f;
		}
	}
	for (uint8_t n=0; n<KKPOMR; n++)
		dane->stKalmanKąta.fKm3[n] = fKm3[n][n];

	//Estymata_x(n) = Estymata_x(n-1) + K(n) * y(n)
	//mnożenie przez K: K(n) *  y(n)		[Stan x Pomiar] * [Pomiar] = [Stan]
	cBłąd |= arm_mat_mult_f32(&mKm3, &mYm3, &mTempS1A);

	//dodanie poprzedniej estymaty: Estymata_x(n-1) + K(n)*(z(n)-H*X(n-1))	[Stan] + [Stan] = [Stan]
	cBłąd |= arm_mat_add_f32(&mX, &mTempS1A, &mTempS1B);

	//zachowaj nieznormalizowany kwaternion
	for (uint8_t n=0; n<KWATER; n++)
		fKwaternionNieZnormalizowany[n] = fTempS1B[n];

	//normalizacja kwaternionu
	cBłąd |= NormalizujWektor(fTempS1B, fTempS1A, KWATER);

	//przepisanie estymaty kwaternionu do wektora stanu
	for (uint8_t n=0; n<KWATER; n++)
		fX[n] = fTempS1A[n];

	//przepisanie estymaty błędu do wektora stanu
	for (uint8_t n=KWATER; n<KKSTAN; n++)
		fX[n] = fTempS1B[n];

	//teraz liczę macierz wariancji i kowariancji, zaczynam od  K(n) * H -> mTempSSA	 [Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mKm3, &mHm3, &mTempSSA);

	//odejmowanie (I - K(n) * H) -> mTempSSB
	cBłąd |= arm_mat_sub_f32(&mI, &mTempSSA, &mTempSSB);

	//mnożenie (I-K(n)*H) * P(n-1) -> mTempSSA 	[Stan x Stan] * [Stan x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSSB, &mP, &mTempSSA);

	//transpozycja: (I-K(n)*H)^T-> mTempSSC
	cBłąd |= arm_mat_trans_f32(&mTempSSB, &mTempSSC);

	//mnożenie: (I-K(n)*H)*P(n-1) * (I-K(n)*H)^T
	cBłąd |= arm_mat_mult_f32(&mTempSSA, &mTempSSC, &mTempSSB);

	//mnożenie 	K(n) * R(n)  -> mTempSPA  	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mKm3, &mRm3, &mTempSPA);

	//transpozycja K(n)^T -> mTempPSA  		[Stan x Pomiar] -> [Pomiar x Stan]
	cBłąd |= arm_mat_trans_f32(&mKm3, &mTempPSA);

	//mnożenie 	(K(n)*R(n)) * (K(n)^T) 	 	[Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSPA, &mTempPSA, &mTempSSA);

	//finalne sumowanie ((I-K(n)*H)*P(n-1)*(I*K(n)*H)^T) + (K(n)*R(n)*K(n)^T) -> P(n)
	cBłąd |= arm_mat_add_f32(&mTempSSB, &mTempSSA, &mP);

	//uwzględnij znormalizowany kwaternion w macierzy P: wyznacz jakobian normalizacji i przelicz P = J * P * J^T
	NormalizujKwaternionP(fKwaternionNieZnormalizowany, &mP);
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja aktualizuje stan filtra na podstawie nowego pomiaru żyroskopami
// Parametry:
//	*fPredkościKątowe1, *fPredkościKątowe1 - wskaźnik na składowe prędkoiści kątowych obu żyroskopów
//  *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t AktulizacjaRóżnicąŻyroFiltraKalmanaKątów10X9Z(float *fPredkościKątowe1, float *fPredkościKątowe2, stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;

	//obliczenie innowacji
	for (uint8_t n=0; n<KKPOMR; n++)
		fYży[n] = *(fPredkościKątowe1 + n) - *(fPredkościKątowe2 + n) - (fX[4+n] - fX[7+n]);

	//macierz obserwacji biasu żyroskopów  [Pomiar x Stan]
	fHży[0][4] = fHży[1][5] = fHży[2][6] =  1.0f;
	fHży[0][7] = fHży[1][8] = fHży[2][9] = -1.0f;

	//liczę współczynnik wzmocnienia Kalmana: mKży,
	//najpierw transponowane H -> mTempSPA	 [Pomiar x Stan] -> [Stan x Pomiar]
	cBłąd |= arm_mat_trans_f32(&mHży, &mTempSPA);

	// P(n-1) * (H^T) -> mPH				[Stan x Stan] * [Stan x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mP, &mTempSPA, &mPH);

	//H * (P(n-1)*H^T) -> mTempPPA			[Pomiar x Stan] * [Stan x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mHży, &mPH, &mTempPPA);

	//(H*P(n-1)*H^T) + R(n) -> mTempPPB 	[Pomiar x Pomiar] + [Pomiar x Pomiar] = [Pomiar x Pomiar]
	cBłąd |= arm_mat_add_f32(&mTempPPA, &mRży, &mTempPPB);

	//inwersja powyższego: (H*P(n-1)*H^T+R(n))^-1 -> mTempPPA	[Pomiar x Pomiar] -> [Pomiar x Pomiar]
	cBłąd |= arm_mat_inverse_f32(&mTempPPB, &mTempPPA);

	//finalne mnożenie: (P(n-1)*H^T) * ((H*P(n-1)*H^T+R(n))^-1) -> mK	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mPH, &mTempPPA, &mKży);

	//dla odpowiednio dużych prędkosci kątowych nie licz biasu aby błędy nie przesiąkały do niego
	if (fNormaOmega > MAX_OMEGA)
	{
		for (uint8_t i = 4; i < KKSTAN; i++)
		{
			for (uint8_t j = 0; j < KKPOMR; j++)
				fKży[i][j] = 0.0f;
		}
	}
	for (uint8_t n=0; n<KKPOMR; n++)
		dane->stKalmanKąta.fKży[n] = fKży[n][n];

	//Estymata_x(n) = Estymata_x(n-1) + K(n) * y(n)
	//mnożenie przez K: K(n) *  y(n)		[Stan x Pomiar] * [Pomiar] = [Stan]
	cBłąd |= arm_mat_mult_f32(&mKży, &mYży, &mTempS1A);

	//dodanie poprzedniej estymaty: Estymata_x(n-1) + K(n)*(z(n)-H*X(n-1))	[Stan] + [Stan] = [Stan]
	cBłąd |= arm_mat_add_f32(&mX, &mTempS1A, &mTempS1B);

	//zachowaj nieznormalizowany kwaternion
	for (uint8_t n=0; n<KWATER; n++)
		fKwaternionNieZnormalizowany[n] = fTempS1B[n];

	//normalizacja kwaternionu
	cBłąd |= NormalizujWektor(fTempS1B, fTempS1A, KWATER);

	//przepisanie estymaty kwaternionu do wektora stanu
	for (uint8_t n=0; n<KWATER; n++)
		fX[n] = fTempS1A[n];

	//przepisanie estymaty błędu do wektora stanu
	for (uint8_t n=KWATER; n<KKSTAN; n++)
		fX[n] = fTempS1B[n];

	//uwzględnij znormalizowany kwaternion w macierzy P: wyznacz jakobian normalizacji i przelicz P = J * P * J^T
	//NormalizujKwaternionP(fX, &mP);

	//teraz liczę macierz wariancji i kowariancji, zaczynam od  K(n) * H -> mTempSSA	 [Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mKży, &mHży, &mTempSSA);

	//odejmowanie (I - K(n) * H) -> mTempSSB
	cBłąd |= arm_mat_sub_f32(&mI, &mTempSSA, &mTempSSB);

	//mnożenie (I-K(n)*H) * P(n-1) -> mTempSSA 	[Stan x Stan] * [Stan x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSSB, &mP, &mTempSSA);

	//transpozycja: (I-K(n)*H)^T-> mTempSSC
	cBłąd |= arm_mat_trans_f32(&mTempSSB, &mTempSSC);

	//mnożenie: (I-K(n)*H)*P(n-1) * (I-K(n)*H)^T
	cBłąd |= arm_mat_mult_f32(&mTempSSA, &mTempSSC, &mTempSSB);

	//mnożenie 	K(n) * R(n)  -> mTempSPA  	[Stan x Pomiar] * [Pomiar x Pomiar] = [Stan x Pomiar]
	cBłąd |= arm_mat_mult_f32(&mKży, &mRży, &mTempSPA);

	//transpozycja K(n)^T -> mTempM24  		[Stan x Pomiar] -> [Pomiar x Stan]
	cBłąd |= arm_mat_trans_f32(&mKży, &mTempPSA);

	//mnożenie 	(K(n)*R(n)) * (K(n)^T) 	 	[Stan x Pomiar] * [Pomiar x Stan] = [Stan x Stan]
	cBłąd |= arm_mat_mult_f32(&mTempSPA, &mTempPSA, &mTempSSA);

	//finalne sumowanie ((I-K(n)*H)*P(n-1)*(I*K(n)*H)^T) + (K(n)*R(n)*K(n)^T) -> P(n)
	cBłąd |= arm_mat_add_f32(&mTempSSB, &mTempSSA, &mP);
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja normalizuje kwaternion i uwzględnia jego zmianę w macierzy P kowariancji predykcji: P = J * P * J^T
// Parametry:
//  *q - wskaźnik na kwaternion
//  *mP - wskaźnik na macierz P
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
uint8_t NormalizujKwaternionP(float *q, arm_matrix_instance_f32 *mP)
{
	uint8_t cBłąd = BLAD_OK;

    float r = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    if (r < 1e-12f)
        return BLAD_ZLE_DANE;

    for (uint8_t n=0; n<KWATER; n++)
    	q[n] = q[n] / r;

    float fJ[KKSTAN][KKSTAN] = {0};
    arm_matrix_instance_f32 mJ   = {KKSTAN, KKSTAN, &fJ[0][0]};		//macierz jakobianu normalizacji

   	// Jacobian normalizacji kwaternionu
   	for (uint8_t i=0; i<KWATER; i++)
   	{
   		for (uint8_t j=0; j<KWATER; j++)
   		{
   			fJ[i][j] = ((i == j) ? 1.0f : 0.0f) - q[i] * q[j];
   			fJ[i][j] /= r;
   		}
   	}

    // Biasy pozostają bez zmian
   	for (uint8_t i=KWATER; i<KKSTAN; i++)
   		fJ[i][i] = 1.0f;

    //Obliczam: P = J * P * J^T
    cBłąd |= arm_mat_mult_f32(&mJ, mP, &mTempSSA);
    cBłąd |= arm_mat_trans_f32(&mJ, &mTempSSB);
    cBłąd |= arm_mat_mult_f32(&mTempSSA, &mTempSSB, mP);
    return cBłąd;
}

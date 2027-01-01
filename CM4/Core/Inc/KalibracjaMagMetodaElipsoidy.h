/*
 * KalibracjaMagMetodaElipsoidy.h
 *
 *  Created on: 29 gru 2026
 *      Author: PitLab
 */

#ifndef INC_KALIBRACJAMAGMETODAELIPSOIDY_H_
#define INC_KALIBRACJAMAGMETODAELIPSOIDY_H_
#include "SysDefCM4.h"
#include "wymiana.h"
#include "arm_math.h"


#define KAL_N 9

typedef struct
{
    float fNormal[KAL_N][KAL_N];
    float fRHS[KAL_N];
    float fWspNorm;
    uint16_t sLiczbaPróbek;
} stKalibracjaMag_t;

typedef struct
{
	float fPrzesunięcie[3];		//przesuniecie zera dla wszystkich metod
	float fSkalowanie[3];		//mnożnik składowych uzyskany metodą klasyczną
	float fMacierzKor[3][3];	//macierz korekcyjna gdzie główna przekątna to mnożnik
} stKorekcjaMag_t;

uint8_t InicjujKalibracjeMagElipsoida(stWymianyCM4_t *dane);
uint8_t ZbierajProbkiMagElipsoida(float *fMag, stKalibracjaMag_t *stKal);
uint8_t ZbierajDaneMagDoKalibracjiElipsoida(stWymianyCM4_t *dane);
uint8_t DopasujDoElipsoidy(stKalibracjaMag_t *stKal, float fB0, stKorekcjaMag_t *stKor);
uint8_t Rozwiaz9(float A[9][9], float b[9], float x[9]);
uint8_t Rozwiaz3(float A[3][3], float b[3], float x[3]);
uint8_t Choleski3(float A[3][3], float L[3][3]);
uint8_t PierwiastekMacierzy3(float A[3][3], float S[3][3]);
void KorygujMagnetometrMetodaDopasowaniaElipsoidy(const stKorekcjaMag_t *stKor,	float *fMagSur, float *fMagKor);


#endif /* INC_KALIBRACJAMAGMETODAELIPSOIDY_H_ */

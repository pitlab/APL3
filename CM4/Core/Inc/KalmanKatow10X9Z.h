/*
 * KalmanKatow7X9Z.h
 *
 *  Created on: 22 wrz 2026
 *      Author: PitLab
 */

#ifndef INC_KALMANKATOW7X9Z_H_
#define INC_KALMANKATOW7X9Z_H_

#include "SysDefCM4.h"
#include "wymiana.h"
#include "arm_math.h"

#define KKSTAN		10	//rozmiar wektora stanu filtra katów
#define KWATER		4	//rozmiar kwaternionu
#define KKPOMR		3	//rozmiar wektora pomiaru filtra katów

#define WARIANCJA_PROCESU_ZYRO		1.0e-11f	//określa jak szybko może przesuwać sie poziom zera żyroskopu
#define WARIANCJA_POMIARU_ZYRO1		5.0e-3f		//określa jak szybko może zmieniać sie pomiar żyroskopu
#define WARIANCJA_POMIARU_ZYRO2		6.0e-3f		//określa jak szybko może zmieniać sie pomiar żyroskopu
#define WARIANCJA_POMIARU_ACEL1 	5.0e-3f		//określa jak szybko może zmieniać sie pomiar akcelerometru
#define WARIANCJA_POMIARU_ACEL2 	5.0e-3f		//określa jak szybko może zmieniać sie pomiar akcelerometru
#define WARIANCJA_POMIARU_MAGN1 	5.0e-1f		//określa jak szybko może zmieniać sie pomiar magnetometru - uwaga: do obliczenia wariancji wektor musi być znormalizowany, bo w takiej formie występuje w filtrze
#define WARIANCJA_POMIARU_MAGN2 	5.0e-1f		//określa jak szybko może zmieniać sie pomiar magnetometru
#define WARIANCJA_POMIARU_MAGN3 	5.0e-1f		//określa jak szybko może zmieniać sie pomiar magnetometru

#define MAX_OMEGA	0.1f		//maksymalna prędkosć katowa dla jakiej liczone jest wzmocnienie kalmana


uint8_t InicjujFiltrKalmanaKątów10X9Z(stWymianyCM4_t *dane);
uint8_t PredykcjaFiltraKalmanaKątów10X9Z(float *fPredkościKątowe1, float *fPredkościKątowe2, stWymianyCM4_t *dane);
uint8_t AktulizacjaAkcelerometrem1FiltraKalmanaKątów10X9Z(float *fAkcel, stWymianyCM4_t *dane);
uint8_t AktulizacjaAkcelerometrem2FiltraKalmanaKątów10X9Z(float *fAkcel, stWymianyCM4_t *dane);
uint8_t AktulizacjaMagnetometrem1FiltraKalmanaKątów10X9Z(float *fMagne, stWymianyCM4_t *dane);
uint8_t AktulizacjaMagnetometrem2FiltraKalmanaKątów10X9Z(float *fMagne, stWymianyCM4_t *dane);
uint8_t AktulizacjaMagnetometrem3FiltraKalmanaKątów10X9Z(float *fMagne, stWymianyCM4_t *dane);
uint8_t AktulizacjaRóżnicąŻyroFiltraKalmanaKątów10X9Z(float *fPredkościKątowe1, float *fPredkościKątowe2, stWymianyCM4_t *dane);
uint8_t NormalizujKwaternionP(float *q, arm_matrix_instance_f32 *mP);

#endif /* INC_KALMANKATOW7X9Z_H_ */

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

#define KKSTAN		7	//rozmiar wektora stanu filtra katów
#define KWATER		4	//rozmiar kwaternionu
#define KKPOMR		3	//rozmiar wektora pomiaru filtra katów

#define WARIANCJA_SZUMU_PROCESU_ZYRO	1.0e-11f	//określa jak szybko może przesuwać sie poziom zera żyroskopu
#define WARIANCJA_SZUMU_POMIARU_ZYRO	5.0e-3f		//określa jak szybko może zmieniać sie pomiar żyroskopu
#define WARIANCJA_SZUMU_POMIARU_ACEL1 	5.0e-3f		//określa jak szybko może zmieniać sie pomiar akcelerometru
#define WARIANCJA_SZUMU_POMIARU_ACEL2 	5.0e-3f		//określa jak szybko może zmieniać sie pomiar akcelerometru
#define WARIANCJA_SZUMU_POMIARU_MAGN1 	5.0e-1f		//określa jak szybko może zmieniać sie pomiar magnetometru - uwaga: do obliczenia wariancji wektor musi być znormalizowany, bo w takiej formie występuje w filtrze
#define WARIANCJA_SZUMU_POMIARU_MAGN2 	5.0e-1f		//określa jak szybko może zmieniać sie pomiar magnetometru
#define WARIANCJA_SZUMU_POMIARU_MAGN3 	5.0e-1f		//określa jak szybko może zmieniać sie pomiar magnetometru



uint8_t InicjujFiltrKalmanaKątów7X9Z(stWymianyCM4_t *dane);
uint8_t PredykcjaFiltraKalmanaKątów7X9Z(float *fPredkościKątowe, stWymianyCM4_t *dane);
//uint8_t AktulizacjaAkcelerometremFiltraKalmanaKątów7X9Z(float *fAkcel);
uint8_t AktulizacjaAkcelerometrem1FiltraKalmanaKątów7X9Z(float *fAkcel, stWymianyCM4_t *dane);
uint8_t AktulizacjaAkcelerometrem2FiltraKalmanaKątów7X9Z(float *fAkcel, stWymianyCM4_t *dane);
uint8_t AktulizacjaMagnetometrem1FiltraKalmanaKątów7X9Z(float *fMagne);
uint8_t AktulizacjaMagnetometrem2FiltraKalmanaKątów7X9Z(float *fMagne);
uint8_t AktulizacjaMagnetometrem3FiltraKalmanaKątów7X9Z(float *fMagne);
uint8_t NormalizujKwaternionP(float *q, arm_matrix_instance_f32 *mP);

#endif /* INC_KALMANKATOW7X9Z_H_ */

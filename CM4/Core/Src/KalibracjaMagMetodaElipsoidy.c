//////////////////////////////////////////////////////////////////////////////
//
// AutoPitLot v3.0
// Kalibracja magnetometru polegajaca na dopasowaniu do elipsoidy metodą najmniejszych kwadratów z pełną macierzą korekcyjną
// Zakładamy, że surowy pomiar magnetometru opisuje elipsoidę: (x-o)^T * A*(x-o) = 1
//  gdzie: x = [x,y,z]^T - pomiar; o - wektor offsetu, A - macierz 3x3 = [[a11, a12, a13], [a12, a22, a23], [a13, a23, a33]]
// Do wyznaczenia parametrów elipsoidy potrzebujemy macierzy M, dla której: M^T * M = B0^2 * A
//  gdzie: B0 - nominalna długość wektora magnetycznego
// Wtedy końcowa korekcja ma postać: xkal = M*(xsur = o)
//  gdzie: xkal - skalibrowany pomiar , xsur - dane surowe z magnetometru
// Przyjmujemy równanie elipsoidy: p0x^2 + p1y^2 + p2z^2 + 2p3xy + 2p4xz + 2p5yz + 2p6x + 2p7y + 2p8z = 1
// Współczynniki (p0..p8) wyznaczymy metodą najmniejszych kwadratów.
// Dla każdej próbki tworzymy wektor: fWektorF = [x^2, y^2, z^2, 2xy, 2xz, 2yz, 2x, 2y, 2z]
// Następnie akumulujemy: N = suma(fWektorF^T * fWektorF)  oraz b = suma(fWektorF^T)
// Finalnie rozwiązujemy: N * p = b

//
// (c) PitLab 2026
// https://www.pitlab.pl
//////////////////////////////////////////////////////////////////////////////
#include <KalibracjaMagMetodaElipsoidy.h>
#include <Fram.h>



stKalibracjaMag_t stDopasowanieDoElipsoidyMag1, stDopasowanieDoElipsoidyMag2, stDopasowanieDoElipsoidyMag3;
stKorekcjaMag_t stKorekcjaMag1, stKorekcjaMag2, stKorekcjaMag3;



////////////////////////////////////////////////////////////////////////////////
// Funkcja inicjuje dane kalibracyjne
// Parametry: *dane - wskaźnik na strukturę danych
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t InicjujKalibracjeMagElipsoida(stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;

	//czyść akumulatory wyników cząstkowych
	memset(&stDopasowanieDoElipsoidyMag1, 0, sizeof(stDopasowanieDoElipsoidyMag1));
	memset(&stDopasowanieDoElipsoidyMag2, 0, sizeof(stDopasowanieDoElipsoidyMag2));
	memset(&stDopasowanieDoElipsoidyMag3, 0, sizeof(stDopasowanieDoElipsoidyMag3));
	stDopasowanieDoElipsoidyMag1.fWspNorm = 1.0f;
	stDopasowanieDoElipsoidyMag2.fWspNorm = 1.0f;
	stDopasowanieDoElipsoidyMag3.fWspNorm = 1.0f;

	//zeruj liczniki próbek zebranych z poszczególnych magnetometrów
	dane->uRozne.U16[POSTEP_U16_KALIBRACJI1] = stDopasowanieDoElipsoidyMag1.sLiczbaPróbek = 0;
	dane->uRozne.U16[POSTEP_U16_KALIBRACJI2] = stDopasowanieDoElipsoidyMag2.sLiczbaPróbek = 0;
	dane->uRozne.U16[POSTEP_U16_KALIBRACJI3] = stDopasowanieDoElipsoidyMag3.sLiczbaPróbek = 0;
	return cBłąd;
}


/////////////////////////////////////////////////////////////////////////////////
// Funkcja zbiera dane magnetometrów 1, 2 i 3 w celu ich kalibracji metodą najmniejszych kwadratów
// wyniki przekazuje w strukturze uRozne.f32[0..2] = biasy mag1, uRozne.f32[3] = natężenie pola mag1,
// uRozne.f32[4..6] = biasy mag2, uRozne.f32[7] = natężenie pola mag2, uRozne.f32[8..10] = biasy mag3, uRozne.f32[11] = natężenie pola mag3,
// Parametry: *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t ZbierajDaneMagDoKalibracjiElipsoida(stWymianyCM4_t *dane)
{
	uint8_t cBłąd = BLAD_OK;

	if ((stDopasowanieDoElipsoidyMag1.sLiczbaPróbek < LICZBA_POMIAROW_MAG_DOPASOWANIA_DO_SFERY) && (dane->sNowyPomiar & NP_KAL_MAG1))		//jest nowy pomiar
	{
		cBłąd = ZbierajProbkiMagElipsoida(&dane->fMagne1[0], &stDopasowanieDoElipsoidyMag1);
		dane->uRozne.U16[POSTEP_U16_KALIBRACJI1] = stDopasowanieDoElipsoidyMag1.sLiczbaPróbek;
		if (stDopasowanieDoElipsoidyMag1.sLiczbaPróbek == LICZBA_POMIAROW_MAG_DOPASOWANIA_DO_SFERY)
		{
			cBłąd = DopasujDoElipsoidy(&stDopasowanieDoElipsoidyMag1, NOMINALNE_MAGN, &stKorekcjaMag1);
			for (uint8_t n=0; n<3; n++)
			{
				dane->uRozne.f32[n] = stKorekcjaMag1.fPrzesunięcie[n];
				ZapiszFramFloat(FAH_MAGN1_SKLADNIK_X + 4*n, stKorekcjaMag1.fPrzesunięcie[n]);
				for (uint8_t m=0; m<3; m++)
					ZapiszFramFloat(FAH_MAG1_ELIPSOIDA + n*3 + m, stKorekcjaMag1.fMacierzKor[n][m]);
			}
			stDopasowanieDoElipsoidyMag1.sLiczbaPróbek++;	//dzięki temu nie wykona się wielokrotnie
		}
		dane->sNowyPomiar &= ~NP_KAL_MAG1;
	}

	if ((stDopasowanieDoElipsoidyMag2.sLiczbaPróbek < LICZBA_POMIAROW_MAG_DOPASOWANIA_DO_SFERY) && (dane->sNowyPomiar & NP_KAL_MAG2))	//jest nowy pomiar
	{
		cBłąd = ZbierajProbkiMagElipsoida(&dane->fMagne2[0], &stDopasowanieDoElipsoidyMag2);
		dane->uRozne.U16[POSTEP_U16_KALIBRACJI2] = stDopasowanieDoElipsoidyMag2.sLiczbaPróbek;
		if (stDopasowanieDoElipsoidyMag2.sLiczbaPróbek == LICZBA_POMIAROW_MAG_DOPASOWANIA_DO_SFERY)
		{
			cBłąd = DopasujDoElipsoidy(&stDopasowanieDoElipsoidyMag2, NOMINALNE_MAGN, &stKorekcjaMag2);
			for (uint8_t n=0; n<3; n++)
			{
				dane->uRozne.f32[4+n] = stKorekcjaMag2.fPrzesunięcie[n];
				ZapiszFramFloat(FAH_MAGN2_SKLADNIK_X + 4*n, stKorekcjaMag2.fPrzesunięcie[n]);
				for (uint8_t m=0; m<3; m++)
					ZapiszFramFloat(FAH_MAG2_ELIPSOIDA + n*3 + m, stKorekcjaMag2.fMacierzKor[n][m]);
			}
			stDopasowanieDoElipsoidyMag2.sLiczbaPróbek++;	//dzięki temu nie wykona się wielokrotnie
		}
		dane->sNowyPomiar &= ~NP_KAL_MAG2;
	}

	if ((stDopasowanieDoElipsoidyMag3.sLiczbaPróbek < LICZBA_POMIAROW_MAG_DOPASOWANIA_DO_SFERY) && (dane->sNowyPomiar & NP_KAL_MAG3))	//jest nowy pomiar
	{
		cBłąd = ZbierajProbkiMagElipsoida(&dane->fMagne3[0], &stDopasowanieDoElipsoidyMag3);
		dane->uRozne.U16[POSTEP_U16_KALIBRACJI3] = stDopasowanieDoElipsoidyMag3.sLiczbaPróbek;
		if (stDopasowanieDoElipsoidyMag3.sLiczbaPróbek == LICZBA_POMIAROW_MAG_DOPASOWANIA_DO_SFERY)
		{
			cBłąd = DopasujDoElipsoidy(&stDopasowanieDoElipsoidyMag3, NOMINALNE_MAGN, &stKorekcjaMag3);
			for (uint8_t n=0; n<3; n++)
			{
				dane->uRozne.f32[8+n] = stKorekcjaMag3.fPrzesunięcie[n];
				ZapiszFramFloat(FAH_MAGN3_SKLADNIK_X + 4*n, stKorekcjaMag3.fPrzesunięcie[n]);
				for (uint8_t m=0; m<3; m++)
					ZapiszFramFloat(FAH_MAG3_ELIPSOIDA + n*3 + m, stKorekcjaMag3.fMacierzKor[n][m]);
			}
			stDopasowanieDoElipsoidyMag3.sLiczbaPróbek++;	//dzięki temu nie wykona się wielokrotnie
		}
		dane->sNowyPomiar &= ~NP_KAL_MAG3;
	}
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja liczy z surowych danych wartość wektora F i sumuje go w strukturze danych kalibracyjnych
// Parametry:
//  *fMag - wskaźnika na surowe dane z magnetometru
//  *stKal -wskaźnik na strukturę danych kalibracyjnych
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t ZbierajProbkiMagElipsoida(float *fMag, stKalibracjaMag_t *stKal)
{
	uint8_t cBłąd = BLAD_OK;
	float x, y, z;

	x = *(fMag+0) / stKal->fWspNorm;
	y = *(fMag+1) / stKal->fWspNorm;
	z = *(fMag+2) / stKal->fWspNorm;

	/*float fWektorF[KAL_N] = {*(fMag+0) * *(fMag+0), *(fMag+1) * *(fMag+1), *(fMag+2) * *(fMag+2),	//x^2, y^2, z^2
			2.0 * *(fMag+0) * *(fMag+1), 2.0 * *(fMag+0) * *(fMag+2), 2.0 * *(fMag+1) * *(fMag+2),	//2xy, 2xz, 2yz
			2.0 * *(fMag+0), 2.0 * *(fMag+1), 2.0 * *(fMag+2)};										//2x, 2y, 2z */

	float fWektorF[KAL_N] = {x*x, y*y, z*z, 2.0*x*y, 2.0*x*z, 2.0*y*z, 2.0*x, 2.0*y, 2.0*z};

	for (uint8_t n=0; n<KAL_N; n++)
	{
		stKal->fRHS[n] += fWektorF[n];		//suma(fWektorF^T)
		for (uint8_t m=0; m<KAL_N; m++)
			stKal->fNormal[n][m] += fWektorF[n] * fWektorF[m];	//suma(fWektorF^T * fWektorF)
	}

	stKal->sLiczbaPróbek++;
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja wykonuje dpasowanie do elipsoidy zebranych danych
// Parametry:
//  *stKal - wskaźnik na strukturę danych do obliczenia kalibracji
//  fB0 - nominalna wartość pola magnetycznego
//  *stKor - wskaźnik na strukturę finalnych danych korekcyjnych
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t DopasujDoElipsoidy(stKalibracjaMag_t *stKal, float fB0, stKorekcjaMag_t *stKor)
{
	uint8_t cBłąd = BLAD_OK;

	if (stKal->fWspNorm <= 0.0)
		return BLAD_ZLE_DANE;

	if (stKal->sLiczbaPróbek < 20)
		return BLAD_ZLA_ILOSC_DANYCH;

	float fWspP[KAL_N] = {0};

	cBłąd = Rozwiaz9(stKal->fNormal, stKal->fRHS, fWspP);
	if (cBłąd)
		return cBłąd;

	float Q[3][3] =
	{
		{fWspP[0], fWspP[3], fWspP[4]},
		{fWspP[3], fWspP[1], fWspP[5]},
		{fWspP[4], fWspP[5], fWspP[2]}
	};

	float q[3] = {fWspP[6], fWspP[7], fWspP[8]};
	float c[3] = {0};

	// c = -Q^-1 * q
	float minus_q[3] = {-q[0], -q[1], -q[2]};

	cBłąd = Rozwiaz3(Q, minus_q, c);
	if (cBłąd)
		return cBłąd;

	// beta = 1 + c^T * Q * c
	float beta = 1.0;
	for (uint8_t i=0; i<3; i++)
		for (uint8_t j=0; j<3; j++)
			beta += c[i] * Q[i][j] * c[j];

	if (beta <= 1e-12)
		return BLAD_ZLE_DANE;

	// A = Q / beta
	float A[3][3];
	for (uint8_t i=0; i<3; i++)
		for (uint8_t j=0; j<3; j++)
			A[i][j] = Q[i][j] / beta;

	//Dekompozycja Choleskiego: A = L * L^T
	float L[3][3];
	cBłąd = Cholesky3(A, L);
	if (cBłąd)
		return cBłąd;

	//oblicz przesunięcie względem zera
	for (uint8_t i=0; i<3; i++)
		stKor->fPrzesunięcie[i] = c[i] * stKal->fWspNorm;

	// M = (B0 / norm_scale) * L^T
	float factor = fB0 / stKal->fWspNorm;

	for (uint8_t i=0; i<3; i++)
	{
		for (uint8_t j=0; j<3; j++)
			stKor->fMacierzKor[i][j] = factor * L[j][i];
	}
	return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja rozwiązuje równanie stosując eliminację Gaussa z cześciowym wyborem elementu głównego
// Parametry:
//	*stDopasowanieDoSfery - wskaźnik na strukturę akumulowanych danych pomiarowych
//	*stWynikiDopasowania - wskaźnik na strukturę zawierjącą wyniki dopasowania do sfery
// Parametry: *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t Rozwiaz9(float A[9][9], float b[9], float x[9])
{
	uint8_t cBłąd = BLAD_OK;
	float m[9][10];

	for (uint8_t i=0; i<KAL_N; i++)
	{
		for (uint8_t j= 0; j<9; j++)
			m[i][j] = A[i][j];

		m[i][9] = b[i];
	}

	for (uint8_t k=0; k<9; k++)
	{
		int pivot = k;
		float max = fabsf(m[k][k]);

		for (uint8_t i=k+1; i<9; i++)
		{
			if (fabsf(m[i][k]) > max)
			{
				max = fabsf(m[i][k]);
				pivot = i;
			}
		}

		if (max < 1e-12)
			return BLAD_ZLE_DANE;

		if (pivot != k)
		{
			for (uint8_t j=k; j<10; j++)
			{
				float tmp = m[k][j];
				m[k][j] = m[pivot][j];
				m[pivot][j] = tmp;
			}
		}

		for (uint8_t i=k+1; i<9; i++)
		{
			float factor = m[i][k] / m[k][k];

			for (uint8_t j=k; j<10; j++)
				m[i][j] -= factor * m[k][j];
		}
	}

	for (int8_t i=8; i>=0; i--)
	{
		float sum = m[i][9];

		for (uint8_t j=i+1; j<9; j++)
			sum -= m[i][j] * x[j];
		x[i] = sum / m[i][i];
	}
	return cBłąd;
}


////////////////////////////////////////////////////////////////////////////////
// Funkcja rozwiązuje
// Parametry:
//	*stDopasowanieDoSfery - wskaźnik na strukturę akumulowanych danych pomiarowych
//	*stWynikiDopasowania - wskaźnik na strukturę zawierjącą wyniki dopasowania do sfery
// Parametry: *dane - wskaźnik na strukturę danych autopilota
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t Rozwiaz3(float A[3][3], float b[3], float x[3])
{
	uint8_t cBłąd = BLAD_OK;
	float m[3][4];

    for (uint8_t i=0; i<3; i++)
    {
        for (uint8_t j=0; j<3; j++)
            m[i][j] = A[i][j];

        m[i][3] = b[i];
    }

    for (uint8_t k=0; k<3; k++)
    {
        int pivot = k;

        for (uint8_t i=k+1; i<3; i++)
            if (fabsf(m[i][k]) > fabs(m[pivot][k]))
                pivot = i;

        if (fabsf(m[pivot][k]) < 1e-12)
            return BLAD_ZLE_DANE;

        if (pivot != k)
        {
            for (uint8_t j=k; j<4; j++)
            {
            	float t = m[k][j];
                m[k][j] = m[pivot][j];
                m[pivot][j] = t;
            }
        }

        for (uint8_t i=k+1; i<3; i++)
        {
        	float f = m[i][k] / m[k][k];

            for (uint8_t j=k; j<4; j++)
                m[i][j] -= f * m[k][j];
        }
    }

    for (int8_t i=2; i>=0; i--)
    {
    	float s = m[i][3];

        for (uint8_t j=i+1; j<3; j++)
            s -= m[i][j] * x[j];
        x[i] = s / m[i][i];
    }
    return cBłąd;
}



////////////////////////////////////////////////////////////////////////////////
// Funkcja wykonuje rozkład Choleskego.
// Potrzebujemy macierzy L, dla której: A = L * L^T
// Wówczas: M = B0 * L^T
// możemy wykonywać korekcję: Bkal = M(Bsur - o)
// Parametry:
//	A - macierz korekcyjna
//	L - macierz wynikowa
// Zwraca: kod błędu
////////////////////////////////////////////////////////////////////////////////
uint8_t Cholesky3(float A[3][3], float L[3][3])
{
	uint8_t cBłąd = BLAD_OK;
    memset(L, 0, 9 * sizeof(float));

    for (uint8_t i=0; i<3; i++)
    {
        for (uint8_t j=0; j<=i; j++)
        {
        	float sum = A[i][j];

            for (uint8_t k=0; k<j; k++)
                sum -= L[i][k] * L[j][k];

            if (i == j)
            {
                if (sum <= 1e-12)
                    return BLAD_ZLE_DANE;

                L[i][j] = sqrtf(sum);
            }
            else
            {
                L[i][j] = sum / L[j][j];
            }
        }
    }
    return cBłąd;
}


////////////////////////////////////////////////////////////////////////////////
// Funkcja wykonuje korekcję surowyc danych pomiarowych odejmując przesuniecie zera i korygując wzmocnienia we wszystkich kierunkach
// Parametry:
//	*stKor - wskaźnik na strukturę współczynników korekcyjnych
//  *fMagSur - wskaźnik na surowe dane pomiarowe
//  *fMagKal - wskaźnik na dane po korekcji
// Zwraca: nic
////////////////////////////////////////////////////////////////////////////////
void KorygujMagnetometrMetodaDopasowaniaElipsoidy(const stKorekcjaMag_t *stKor,	float *fMagSur, float *fMagKal)
{
    //uwzględnij przesuniecie względem zera
	float fWektorMag[3] =
    {
        *(fMagSur+0) - stKor->fPrzesunięcie[0],
        *(fMagSur+1) - stKor->fPrzesunięcie[1],
        *(fMagSur+2) - stKor->fPrzesunięcie[2]
    };

    *(fMagKal+0) = stKor->fMacierzKor[0][0] * fWektorMag[0] + stKor->fMacierzKor[0][1] * fWektorMag[1] + stKor->fMacierzKor[0][2] * fWektorMag[2];
    *(fMagKal+1) = stKor->fMacierzKor[1][0] * fWektorMag[0] + stKor->fMacierzKor[1][1] * fWektorMag[1] + stKor->fMacierzKor[1][2] * fWektorMag[2];
    *(fMagKal+2) = stKor->fMacierzKor[2][0] * fWektorMag[0] + stKor->fMacierzKor[2][1] * fWektorMag[1] + stKor->fMacierzKor[2][2] * fWektorMag[2];
}



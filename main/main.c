#include <stdio.h>
#include <math.h>
#include <esp_dsp.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <unistd.h>
#include <stdbool.h>
#include <errno.h>
#include "esp_timer.h"
#include "freertos/queue.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "freertos/event_groups.h"

#define PI 3.14159265
#define MINTAK_SZAMA 256
#define MINTAVETEL_HZ 25600.0f
#define SPEKTRUMPONTOK (MINTAK_SZAMA / 2 + 1)
#define REFERENCIA_BLOKKOK 50U
#define RMS_ELTERES_HATAR  0.10f  // m/s², a tesztjelhez

typedef struct {
    unsigned blokk;
    float rms;
    float dominans_hz;
    float amplitudok[SPEKTRUMPONTOK];
} Spektrum;

static QueueHandle_t spektrum_sor;

#define MERES_KERVE  (1U << 0)
#define MERES_LEALLT (1U << 1)

static EventGroupHandle_t meres_jelek;

static void tesztjel_keszites(float ertekek[], int meret, float frekvencia_hz, float amplitudo2){
    const float amplitudo1 = 2.0f;
    const float frekvencia_gyengebb = 1200.0f; // Gyengébb frekvencia a tesztjelben

    for(int n=0; n<meret; n++){
        float ido_s=(float)n/MINTAVETEL_HZ;
        ertekek[n]=amplitudo1*sinf(2.0f*PI*frekvencia_hz*ido_s) + amplitudo2*sinf(2.0f*PI*frekvencia_gyengebb*ido_s);
    }
}

// Az effektív érték (RMS) számítása
static float effektiv_ertek(const float ertekek[], int meret){
    if (meret <= 0) {
        return NAN;
    }
    float negyzetosszeg=0.0f;
    for(int i=0; i<meret; i++){
        negyzetosszeg+=ertekek[i]*ertekek[i];
    }
    return sqrtf(negyzetosszeg/(float)meret);
}

// Domináns frekvencia meghatározása FFT segítségével
static float dominans_frekvencia(const float ertekek[], int meret, float mintaveteli_frekvencia_hz, float amplitudok[]){
    float ertekek_komplex[2*meret]; // komplex tömb az FFT-hez
    for(int i=0; i<2*meret; i++){
        if (i%2==0){
            ertekek_komplex[i]=ertekek[i/2]; // valós rész
        }
        else{
            ertekek_komplex[i]=0.0f; // képzetes rész
        }
    }

    esp_err_t hiba = dsps_fft2r_fc32_ansi(ertekek_komplex, meret); // FFT számítás
    if (hiba != ESP_OK) {
        return NAN;
    }

    hiba = dsps_bit_rev_fc32(ertekek_komplex, meret); // Bit-fordítás a frekvenciasorrendbe rendezéshez
    if (hiba != ESP_OK) {
        return NAN;
    }

    float maximum_ertek=0.0f;
    int maximum_index=0;
    for(int i=0; i<=meret/2; i++){
        float valos=ertekek_komplex[2*i];
        float kepzetes=ertekek_komplex[2*i+1];
        float jelenlegi=sqrtf(valos*valos+kepzetes*kepzetes);
        amplitudok[i]=jelenlegi/meret;
        if(i>0 && i<meret/2){
            amplitudok[i]*=2.0f;  // A pozitív és negatív frekvenciák összeadódnak
        }  
        if(amplitudok[i]>maximum_ertek && i>0){
            maximum_ertek=amplitudok[i];
            maximum_index=i;
        }
    }
    return (float)maximum_index*mintaveteli_frekvencia_hz/(float)meret;
}

// Egy sor küldése TCP-kapcsolaton keresztül a Python kliensnek
static bool tcp_kuldes(int kapcsolat, const char *sor, size_t hossz)
{
    size_t elkuldve = 0;

    while (elkuldve < hossz) {
        ssize_t darab = send(kapcsolat, sor + elkuldve, hossz - elkuldve, 0);
        if (darab <= 0) {
            puts("TCP: a küldés megszakadt.");
            return false;
        }
        elkuldve += (size_t)darab;
    }
    return true;
}

// A spektrumadatok küldése
static bool spektrum_kuldese(int kapcsolat)
{
    static Spektrum adat;
    char sor[128];

    if (xQueueReceive(spektrum_sor, &adat, portMAX_DELAY) != pdTRUE) {
        return false;
    }

    int hossz = snprintf(sor, sizeof(sor), "BLOKK,%u,%.4f,%.1f\n", adat.blokk, adat.rms, adat.dominans_hz);

    if (hossz < 0 || (size_t)hossz >= sizeof(sor)) {
        puts("Hiba a blokk fejlécének összeállításakor.");
        return false;
    }
    if (!tcp_kuldes(kapcsolat, sor, (size_t)hossz)) {
        return false;
    }

    for (int i = 0; i < SPEKTRUMPONTOK; i++) {
        hossz = snprintf(sor, sizeof(sor), "PONT,%u,%d,%.4f\n", adat.blokk, i, adat.amplitudok[i]);

        if (hossz < 0 || (size_t)hossz >= sizeof(sor)) {
            printf("Hiba a %d. spektrumpont formázásakor.\n", i);
            return false;
        }

        if (!tcp_kuldes(kapcsolat, sor, (size_t)hossz)) {
            return false;
        }
    }
    return true;
}

// TCP-kapcsolat létrehozása és a Python klienssel való kommunikáció
static void tcp_proba(void *argumentum)
{
    (void)argumentum;
    puts("TCP: beléptem a tcp_proba függvénybe.");

    // A szerver socket létrehozása (ahol az ESP várakozik a Python kliens kapcsolódására)
    int szerver = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (szerver < 0) {
        perror("TCP-socket létrehozása");
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in cim = {
        .sin_family = AF_INET,
        .sin_port = htons(5000),
        .sin_addr.s_addr = htonl(INADDR_ANY)
    };

    if (bind(szerver, (struct sockaddr *)&cim, sizeof(cim)) < 0 ||
        listen(szerver, 1) < 0) {
        perror("Az 5000-es port megnyitása");
    } else {
        for (;;) {
            puts("TCP: várom a Python kapcsolódását.");

            int kapcsolat = accept(szerver, NULL, NULL);
            if (kapcsolat < 0) {
                perror("TCP-kapcsolat fogadása");
                break;
            } else {
                puts("TCP: a Python-kliens csatlakozott.");

                const char uzenet[] = "KAPCSOLAT_RENDBEN\n";
                const size_t hossz = sizeof(uzenet) - 1;
                if (tcp_kuldes(kapcsolat, uzenet, hossz)) {
                    puts("TCP: várom az indítási parancsot.");
                    char parancs;
                    ssize_t darab = recv(kapcsolat, &parancs, 1, 0);
                    if (darab == 1 && parancs == 'I') {  // Indítási parancs fogadása
                        puts("Elindult a spektrumadatok küldése.");
                        xEventGroupSetBits(meres_jelek, MERES_KERVE);
                        while(spektrum_kuldese(kapcsolat)) {
                            darab = recv(kapcsolat, &parancs, 1, MSG_DONTWAIT);
                            if (darab < 0) {
                                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                                    continue;  // Nincs új parancs, jöhet a következő spektrum.
                                }
                                perror("TCP-parancs fogadása");
                                break;
                            }

                            if (darab == 0) {
                                break;  // A Python lezárta a kapcsolatot.
                            }
                            
                            if (parancs == 'L') {  // Leállítási parancs
                                puts("A Python leállította a spektrumküldést.");
                                break;
                            }
                        }
                        xEventGroupClearBits(meres_jelek, MERES_KERVE);
                        xEventGroupWaitBits(meres_jelek, MERES_LEALLT, pdTRUE, pdTRUE, portMAX_DELAY);
                    }
                }
            }
            close(kapcsolat);
        }
    }

    close(szerver);
    vTaskDelete(NULL);
}

// Wi-Fi eseménykezelő
static void wifi_esemeny(void *argumentum, esp_event_base_t tipus, int32_t azonosito, void *adat)
{
    (void)argumentum;

    if (tipus == WIFI_EVENT && azonosito == WIFI_EVENT_STA_START) {
        ESP_ERROR_CHECK(esp_wifi_connect());
    }

    if (tipus == IP_EVENT && azonosito == IP_EVENT_STA_GOT_IP) {
    const ip_event_got_ip_t *esemeny = adat;
    printf("Wi-Fi IP-cím: " IPSTR "\n", IP2STR(&esemeny->ip_info.ip));

    static bool proba_inditva = false;
    if (!proba_inditva) {
        puts("TCP: indítom a próbafeladatot.");

        if (xTaskCreate(tcp_proba, "tcp_proba", 4096, NULL,
                        tskIDLE_PRIORITY + 1, NULL) == pdPASS) {
            proba_inditva = true;
        } else {
            puts("TCP: nem sikerült létrehozni a próbafeladatot.");
        }
    }
}
}

// Wi-Fi indítása és konfigurálása
static void wifi_inditasa(void)
{
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t alap = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&alap));

    ESP_ERROR_CHECK(esp_event_handler_register(
        WIFI_EVENT, WIFI_EVENT_STA_START, wifi_esemeny, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_esemeny, NULL));

    wifi_config_t halozat = { .sta = { .ssid = "Wokwi-GUEST" } };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &halozat));
    ESP_ERROR_CHECK(esp_wifi_start());
}

void app_main(void)
{
    static Spektrum eredmeny;

    esp_err_t hiba;
    hiba = dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE);  // Az FFT inicializálása
    if (hiba  != ESP_OK) {
        printf( "Nem lehetséges az FFT inicializálása. Hiba = %i", hiba);
        return;
    }

    static float jel_400[MINTAK_SZAMA];
    static float jel_400_1200[MINTAK_SZAMA];

    tesztjel_keszites(jel_400, MINTAK_SZAMA, 400.0f, 0.0f);
    tesztjel_keszites(jel_400_1200, MINTAK_SZAMA, 400.0f, 1.0f);

    spektrum_sor = xQueueCreate(1, sizeof(Spektrum));
    if (spektrum_sor == NULL) {
        puts("Nem sikerült létrehozni a spektrum üzenetsorát.");
        return;
    }

    meres_jelek = xEventGroupCreate();
    if (meres_jelek == NULL) {
        puts("Nem sikerült létrehozni a mérésvezérlést.");
        vQueueDelete(spektrum_sor);
        return;
    }

    wifi_inditasa();

    for (;;) {
        xEventGroupWaitBits(meres_jelek, MERES_KERVE, pdFALSE, pdTRUE, portMAX_DELAY);

        TickType_t elozo_ebredes = xTaskGetTickCount();
        unsigned varakozas_nelkul = 0;
        unsigned referencia_db = 0;
        float referencia_osszeg = 0.0f;
        bool elozo_elteres = false;
        int64_t max_feldolgozasi_ido_us = 0;

        for (unsigned blokk = 0; ; blokk++) {
            if ((xEventGroupGetBits(meres_jelek) & MERES_KERVE) == 0) {
                break;
            }

            const float *ertekek = jel_400;
            if (blokk % 200 >= 100) {
                ertekek = jel_400_1200;
            }
                
            int64_t start_us = esp_timer_get_time();
            float rms=effektiv_ertek(ertekek, MINTAK_SZAMA);
            float dominans=dominans_frekvencia(ertekek, MINTAK_SZAMA, MINTAVETEL_HZ, eredmeny.amplitudok);
            bool most_elter = elozo_elteres;

            if (isfinite(rms) && isfinite(dominans)) {
                if (referencia_db < REFERENCIA_BLOKKOK) {
                    referencia_osszeg += rms;
                    referencia_db++;
                } else {
                    float referencia_rms = referencia_osszeg / (float)referencia_db;
                    float kulonbseg = fabsf(rms - referencia_rms);
                    if (kulonbseg > RMS_ELTERES_HATAR) {
                        most_elter = true;
                    } else {
                        most_elter = false;
                    }
                }
            }
            int64_t feldolgozasi_ido_us = esp_timer_get_time() - start_us;
            if (feldolgozasi_ido_us > max_feldolgozasi_ido_us) {
                max_feldolgozasi_ido_us = feldolgozasi_ido_us;
            }

            if (most_elter != elozo_elteres) {
                if (most_elter) {
                    printf("%u. blokk: eltérés a referenciától, RMS = %.4f m/s²\n", blokk, rms);
                } else {
                    printf("%u. blokk: visszatérés a referenciasávba, RMS = %.4f m/s²\n", blokk, rms);
                }
                elozo_elteres = most_elter;
            }

            if (isnan(dominans)) {
                printf("FFT-hiba a %u. blokkban.\n", blokk);
            } else if (blokk % 100 == 0) {
                eredmeny.blokk = blokk;
                eredmeny.rms = rms;
                eredmeny.dominans_hz = dominans;
                xQueueOverwrite(spektrum_sor, &eredmeny);
            }

            if (xTaskDelayUntil(&elozo_ebredes, pdMS_TO_TICKS(10)) == pdFALSE) {
                varakozas_nelkul++;
            }

            if (blokk % 100 == 99) {
                printf("Max. RMS+FFT idő: %lld us, várakozás nélkül: %u/100\n", (long long)max_feldolgozasi_ido_us, varakozas_nelkul);

                max_feldolgozasi_ido_us = 0;
                varakozas_nelkul = 0;
            }
            
        }

        xQueueReset(spektrum_sor);
        puts("A mérési feladat leállt.");
        xEventGroupSetBits(meres_jelek, MERES_LEALLT);
    }


}

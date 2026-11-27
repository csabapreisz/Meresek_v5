#include <stdio.h>
#include <math.h>
#include <esp_dsp.h>
#include <esp_err.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <unistd.h>
#include <stdbool.h>
#include <errno.h>
#include <stdint.h>
#include <string.h>
#include "esp_timer.h"
#include "freertos/queue.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include "lwip/sockets.h"
#include "freertos/event_groups.h"
#include "driver/spi_master.h"

#define PI 3.14159265
#define MINTAK_SZAMA 256
#define MINTAVETEL_HZ 25600.0f
#define SPEKTRUMPONTOK (MINTAK_SZAMA / 2 + 1)
#define REFERENCIA_BLOKKOK 50U
#define RMS_ELTERES_HATAR  0.10f  // m/s², a tesztjelhez
#define MERES_KERVE  (1U << 0)
#define MERES_LEALLT (1U << 1)
#define BLOKKATADAS_LEALLT (1U << 2)

typedef struct {
    unsigned blokk;
    float rms_x;
    float dominans_x_hz;
    float dominans_y_hz;
    float dominans_z_hz;
    char allapot;  // G = referenciagyűjtés, R = referenciasávban, E = eltérés
    float amplitudok_x[SPEKTRUMPONTOK];
    float amplitudok_y[SPEKTRUMPONTOK];
    float amplitudok_z[SPEKTRUMPONTOK];

} Spektrum;

typedef struct {
    float x[MINTAK_SZAMA];
    float y[MINTAK_SZAMA];
    float z[MINTAK_SZAMA];
    unsigned darab;
} MeresiBlokk;

typedef struct {
    spi_device_handle_t szenzor;
    const MeresiBlokk *probablokkok;
} BlokkForras;

static QueueHandle_t spektrum_sor;
static QueueHandle_t blokk_sor;
static EventGroupHandle_t meres_jelek;

static void tesztjel_keszites(float ertekek[], int meret, float frekvencia_hz, float amplitudo2){
    const float amplitudo1 = 2.0f;
    const float frekvencia_gyengebb = 1200.0f; // Gyengébb frekvencia a tesztjelben

    for(int n=0; n<meret; n++){
        float ido_s=(float)n/MINTAVETEL_HZ;
        ertekek[n]=amplitudo1*sinf(2.0f*PI*frekvencia_hz*ido_s) + amplitudo2*sinf(2.0f*PI*frekvencia_gyengebb*ido_s);
    }
}

// A gyorsulásmérőn érkező adatok átváltása
static float kx134_gyorsulas_m_s2(uint8_t felso_bajt, uint8_t also_bajt) {
    int32_t nyers = (int32_t)felso_bajt * 256 + also_bajt;  // A felső bájtot egy bájttal alrébb kell tolni

    if (nyers >= 32768) {
        nyers -= 65536; // Negatív szám értelmezése
    }

    return (nyers / 4096.0f) * 9.80665f;
}

// A pufferben tárolt minták számolása 
static unsigned kx134_puffer_mintak_szama(uint8_t felso_bajt, uint8_t also_bajt){
    unsigned bajtszam = (felso_bajt & 0b00000011u) * 256u + also_bajt;
    unsigned mintaszam = bajtszam / 6;
    return mintaszam;
}

// A gyorsulásmérő választott regiszterének olvasása
static esp_err_t kx134_regiszter_olvasas(spi_device_handle_t szenzor, uint8_t cim, uint8_t *ertek) {
    spi_transaction_t olvasas = {
        .length = 16,
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .tx_data = { (uint8_t)(cim | 0b10000000), 0b00000000 } // Olvasáskor a cím legfelső bitjét 1-re állítjuk: 1000 0000 = 0x80
    };

    printf("SPI-kérés: %02X %02X\n", (unsigned)olvasas.tx_data[0], (unsigned)olvasas.tx_data[1]);

    esp_err_t hiba = spi_device_polling_transmit(szenzor, &olvasas);
    if (hiba == ESP_OK) {
        *ertek = olvasas.rx_data[1];
    }
    return hiba;
}

// A gyorsulásmérő választott regiszterének írása
static esp_err_t kx134_regiszter_iras(spi_device_handle_t szenzor, uint8_t cim, uint8_t ertek) {
    spi_transaction_t iras = {
        .length = 16,
        .flags = SPI_TRANS_USE_TXDATA,
        .tx_data = { (uint8_t)(cim & 0b01111111), ertek } // Íráskor a cím legfelső bitjét 0-ra állítjuk: 0111 1111 = 0x7F
    };

    printf("SPI-írás: %02X %02X\n", (unsigned)iras.tx_data[0], (unsigned)iras.tx_data[1]);
    return spi_device_polling_transmit(szenzor, &iras);
}

// A gyorsulásmérő egy XYZ mintájának olvasása
static esp_err_t kx134_minta_olvasas(spi_device_handle_t szenzor, uint8_t kezdocim, uint8_t minta[6]) {
    const uint8_t kuldendo[7] = {kezdocim | 0b10000000};
    uint8_t fogadott[7];

    spi_transaction_t olvasas = {
        .length = sizeof(kuldendo) * 8,
        .tx_buffer = kuldendo,
        .rx_buffer = fogadott
    };

    esp_err_t hiba = spi_device_polling_transmit(szenzor, &olvasas);
    if (hiba != ESP_OK) {
        return hiba;
    }

    for (int i = 0; i < 6; i++) {
        minta[i] = fogadott[i + 1];
    }
    return ESP_OK;
}

// Új minta olvasása a gyorsulásmérő jelzésére
static esp_err_t kx134_friss_minta_olvasas(spi_device_handle_t szenzor, uint8_t minta[6]) {
    const int64_t hatarido_us = esp_timer_get_time() + 1500000;

    while (esp_timer_get_time() < hatarido_us) {
        uint8_t allapot;
        esp_err_t hiba = kx134_regiszter_olvasas(szenzor, 0x17, &allapot);
        if (hiba != ESP_OK) {
            return hiba;
        }

        if ((allapot & 0b00010000) != 0) {
            return kx134_minta_olvasas(szenzor, 0x08, minta);
        }

        vTaskDelay(1);
    }

    return ESP_ERR_TIMEOUT;
}

// A gyorsulásmérő pufferében tárolt bájtok számának lekérése 
static esp_err_t kx134_pufferszint_olvasas(spi_device_handle_t szenzor, unsigned *mintak_szama) {
    spi_transaction_t olvasas = {
        .length = 24,
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .tx_data = {0x60 | 0b10000000, 0, 0}
    };

    esp_err_t hiba = spi_device_polling_transmit(szenzor, &olvasas);
    if (hiba != ESP_OK) {
        return hiba;
    }

    uint8_t also_bajt = olvasas.rx_data[1];
    uint8_t felso_bajt = olvasas.rx_data[2];
    *mintak_szama = kx134_puffer_mintak_szama(felso_bajt, also_bajt);
    return ESP_OK;
}

// Egy X–Y–Z minta hozzáadása a mérési blokkhoz, ha van még hely
static bool minta_hozzaadasa(MeresiBlokk *blokk, const uint8_t minta[6]) {
    if (blokk->darab >= MINTAK_SZAMA) {
        return false;
    }

    unsigned i = blokk->darab;
    blokk->x[i] = kx134_gyorsulas_m_s2(minta[1], minta[0]);
    blokk->y[i] = kx134_gyorsulas_m_s2(minta[3], minta[2]);
    blokk->z[i] = kx134_gyorsulas_m_s2(minta[5], minta[4]);
    blokk->darab++;

    return true;
}

// A FIFO-ban várakozó teljes mintáknak a mérési blokk szabad helyeire való olvasása
static esp_err_t kx134_blokk_bovitese(spi_device_handle_t szenzor, MeresiBlokk *blokk) {
    unsigned elerheto;
    esp_err_t hiba = kx134_pufferszint_olvasas(szenzor, &elerheto);
    if (hiba != ESP_OK) {
        return hiba;
    }

    uint8_t minta[6];
    for (unsigned i = 0; i < elerheto && blokk->darab < MINTAK_SZAMA; i++) {
        hiba = kx134_minta_olvasas(szenzor, 0x63, minta);
        if (hiba == ESP_OK){
            minta_hozzaadasa(blokk, minta);
        } else {
            return hiba;
        }
    }

    return ESP_OK;
}

// Egy teljes mérési blokk összegyűjtése a gyorsulásmérő FIFO-jából
static esp_err_t kx134_blokk_olvasas(spi_device_handle_t szenzor, MeresiBlokk *blokk) {
    
    esp_err_t hiba = ESP_OK;
    blokk->darab = 0;
    const int64_t hatarido_us = esp_timer_get_time() + 100000;

    while (blokk->darab < MINTAK_SZAMA && hiba == ESP_OK) {
        if (esp_timer_get_time() >= hatarido_us) {
            hiba = ESP_ERR_TIMEOUT;
            break;
        }

        hiba = kx134_blokk_bovitese(szenzor, blokk);
    }

    return hiba;
}

// Az effektív érték (RMS) számítása
static float effektiv_ertek(const float ertekek[], int meret){
    if (meret <= 0) {
        return NAN;
    }
    float negyzetosszeg = 0.0f;
    for(int i = 0; i < meret; i++){
        negyzetosszeg += ertekek[i] * ertekek[i];
    }
    return sqrtf(negyzetosszeg/(float)meret);
}

// Egy blokk csúcsértékének számítása
static float csucsertek(const float ertekek[], int meret){
    if (meret <= 0) {
        return NAN;
    }
    float maximum = 0.0f;
    for (int i = 0; i < meret; i++)
    {
        float nagysag = fabsf(ertekek[i]);
        if(nagysag > maximum){
            maximum = nagysag;
        }
    }
    return maximum;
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
static bool tcp_kuldes(int kapcsolat, const char *sor, size_t hossz) {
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
static bool spektrum_kuldese(int kapcsolat) {
    static Spektrum adat;
    static char szoveg[8192];

    if (xQueueReceive(spektrum_sor, &adat, pdMS_TO_TICKS(100)) != pdTRUE) {
        return (xEventGroupGetBits(meres_jelek) & MERES_LEALLT) == 0;
    }

    int64_t formazas_kezdete_us = esp_timer_get_time();
    int hossz = snprintf(szoveg, sizeof(szoveg), "BLOKK,%u,%.4f,%.1f\nALLAPOT,%u,%c\nSPEKTRUM\n", adat.blokk, adat.rms_x, adat.dominans_x_hz, adat.blokk, adat.allapot);

    size_t tengely_meret = sizeof(adat.amplitudok_x);
    if (hossz < 0 || (size_t)hossz + 3 * tengely_meret > sizeof(szoveg)) {
        puts("A spektrum nem fér el a küldőpufferben.");
        return false;
    }

    size_t foglalt = (size_t)hossz;
    const float *tengelyek[] = {
        adat.amplitudok_x, adat.amplitudok_y, adat.amplitudok_z
    };

    for (int i = 0; i < 3; i++) {
        memcpy(szoveg + foglalt, tengelyek[i], tengely_meret);
        foglalt += tengely_meret;
    }
    int64_t kuldes_kezdete_us = esp_timer_get_time();
    bool siker = tcp_kuldes(kapcsolat, szoveg, foglalt);
    int64_t kuldes_vege_us = esp_timer_get_time();

    static unsigned kiirasok = 0;
    if (siker && kiirasok < 5) {
        printf("Blokk %u | formázás: %lld ms | TCP-küldés: %lld ms\n", adat.blokk, (long long)((kuldes_kezdete_us - formazas_kezdete_us) / 1000), (long long)((kuldes_vege_us - kuldes_kezdete_us) / 1000));
        kiirasok++;
    }

    return siker;
}

// TCP-kapcsolat létrehozása és a Python klienssel való kommunikáció
static void tcp_proba(void *argumentum) {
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
static void wifi_esemeny(void *argumentum, esp_event_base_t tipus, int32_t azonosito, void *adat) {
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

            if (xTaskCreate(tcp_proba, "tcp_proba", 4096, NULL, tskIDLE_PRIORITY + 1, NULL) == pdPASS) {
                proba_inditva = true;
            } else {
                puts("TCP: nem sikerült létrehozni a próbafeladatot.");
            }
        }
    }
}

// Wi-Fi indítása és konfigurálása
static void wifi_inditasa(void) {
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

// A gyorsulásmérő SPI-kapcsolatának inicializálása
static spi_device_handle_t kx134_spi_inditasa(void) {
    spi_bus_config_t busz = {
        .sclk_io_num = 7,   // SCLK/SCL - GPIO7
        .mosi_io_num = 9,   // MOSI/SDI - GPIO9
        .miso_io_num = 8,   // MISO/SDO - GPIO8
        .quadwp_io_num = -1, .quadhd_io_num = -1,
        .data4_io_num = -1, .data5_io_num = -1,
        .data6_io_num = -1, .data7_io_num = -1
    };

    spi_device_interface_config_t beallitas = {
        .spics_io_num = 2,  // nCS - GPIO2
        .clock_speed_hz = 8000000,  // 8 MHz
        .mode = 0,
        .queue_size = 1
    };

    spi_device_handle_t szenzor;
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &busz, SPI_DMA_DISABLED));
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &beallitas, &szenzor));

    return szenzor;
}

// A gyorsulásmérő azonosítása SPI-n keresztül
static esp_err_t kx134_azonositas(spi_device_handle_t szenzor) {
    vTaskDelay(pdMS_TO_TICKS(100));

    uint8_t azonosito;
    esp_err_t hiba = kx134_regiszter_olvasas(szenzor, 0x13, &azonosito);
    if (hiba != ESP_OK) {
        return hiba;
    }

    printf("A gyorsulásmérő válasza: 0x%02X\n", (unsigned)azonosito);
    if (azonosito != 0x46) {
        return ESP_ERR_NOT_FOUND;
    }

    return ESP_OK;
}

// A mintavételi frekvencia és a FIFO beállítása, majd visszaolvasása
static esp_err_t kx134_beallitas(spi_device_handle_t szenzor) {
    const uint8_t mintavetel_regiszter = 0x21;
    const uint8_t mintavetel_beallitas = 0b00001111;
    uint8_t mintavetel_visszaolvasott;

    esp_err_t hiba = kx134_regiszter_iras(szenzor, 0x1B, 0b00000000);
    if (hiba != ESP_OK) {
        return hiba;
    }

    hiba = kx134_regiszter_iras(szenzor, mintavetel_regiszter, mintavetel_beallitas);
    if (hiba != ESP_OK) {
        return hiba;
    }

    hiba = kx134_regiszter_olvasas(szenzor, mintavetel_regiszter, &mintavetel_visszaolvasott);
    if (hiba != ESP_OK) {
        return hiba;
    }

    const uint8_t puffer_regiszter = 0x5F;
    const uint8_t puffer_beallitas = 0b11000000;
    uint8_t puffer_visszaolvasott;

    hiba = kx134_regiszter_iras(szenzor, puffer_regiszter, puffer_beallitas);
    if (hiba != ESP_OK) {
        return hiba;
    }

    hiba = kx134_regiszter_olvasas(szenzor, puffer_regiszter, &puffer_visszaolvasott);
    if (hiba != ESP_OK) {
        return hiba;
    }

    if (mintavetel_visszaolvasott == mintavetel_beallitas && puffer_visszaolvasott == puffer_beallitas) {
        puts("A mintavételi beállítás rendben.");
        return ESP_OK;
    }

    puts("Eltérő beállítás:");
    printf("Mintavételi regiszter: várt 0x%02X, visszaolvasva 0x%02X\n", (unsigned)mintavetel_beallitas, (unsigned)mintavetel_visszaolvasott);
    printf("Pufferregiszter: várt 0x%02X, visszaolvasva 0x%02X\n", (unsigned)puffer_beallitas, (unsigned)puffer_visszaolvasott);
    return ESP_ERR_INVALID_RESPONSE;
}

// A mérési blokkok X tengelyhez tartozó gyorsulásmintáinak kiértékelése
static esp_err_t blokkok_kiertekelese(const MeresiBlokk blokkok[], unsigned darab) {
    static float amplitudok[SPEKTRUMPONTOK];

    for (unsigned i = 0; i < darab; i++) {
        if (blokkok[i].darab != MINTAK_SZAMA) {
            printf("%u. blokk: %u minta érkezett, %u szükséges.\n",
                   i + 1, blokkok[i].darab, (unsigned)MINTAK_SZAMA);
            return ESP_ERR_INVALID_SIZE;
        }

        float rms = effektiv_ertek(blokkok[i].x, MINTAK_SZAMA);
        float dominans = dominans_frekvencia(blokkok[i].x, MINTAK_SZAMA,
                                             MINTAVETEL_HZ, amplitudok);
        if (isnan(dominans)) {
            printf("A(z) %u. blokk FFT-számítása sikertelen.\n", i + 1);
            return ESP_FAIL;
        }

        printf("%u. blokk: X RMS = %.3f m/s², domináns frekvencia = %.0f Hz\n",
               i + 1, rms, dominans);
    }

    return ESP_OK;
}

// A mintapuffer ürítése és a gyorsulásmérő mérésének elindítása
static esp_err_t kx134_meres_inditasa(spi_device_handle_t szenzor) {
    esp_err_t hiba = kx134_regiszter_iras(szenzor, 0x62, 0b00000000);   // A puffer ürítése
    if (hiba != ESP_OK) {
        return hiba;
    }

    return kx134_regiszter_iras(szenzor, 0x1B, 0b11100000); // A mérés, a nagy teljesítményű üzemmód és a friss adat jelzésének bekapcsolása
}

// A gyorsulásmérő mérésének leállítása
static esp_err_t kx134_meres_leallitasa(spi_device_handle_t szenzor) {
    return kx134_regiszter_iras(szenzor, 0x1B, 0b01100000);  // Visszatérés készenléti módba
}

// A gyorsulásmérő beállítása és egy mérési blokk próbaolvasása
static esp_err_t kx134_mintaveteli_proba(spi_device_handle_t szenzor, MeresiBlokk *blokk) {
    puts("A gyorsulásmérő azonosítva: KX134-1211.");
    uint8_t tesztvalasz;
    esp_err_t hiba = kx134_regiszter_olvasas(szenzor, 0x12, &tesztvalasz);

    if (hiba != ESP_OK) {
        return hiba;
    }

    printf("A gyorsulásmérő tesztválasza: 0x%02X\n", (unsigned)tesztvalasz);

    uint8_t minta[6];
    hiba = kx134_meres_inditasa(szenzor);

    for (unsigned i = 0; i < 2 && hiba == ESP_OK; i++) {
        hiba = kx134_blokk_olvasas(szenzor, &blokk[i]);

        if (hiba != ESP_OK) {
            printf("A(z) %u. blokk olvasási hibája %u minta után: %s\n",
                i + 1, blokk[i].darab, esp_err_to_name(hiba));
        }
    }

    if (hiba == ESP_OK) {
        hiba = kx134_friss_minta_olvasas(szenzor, minta);
    }

    if (hiba == ESP_OK) {
        hiba = blokkok_kiertekelese(blokk, 2);
    }

    if (hiba == ESP_OK) {
        float x = kx134_gyorsulas_m_s2(minta[1], minta[0]);
        float y = kx134_gyorsulas_m_s2(minta[3], minta[2]);
        float z = kx134_gyorsulas_m_s2(minta[5], minta[4]);
        printf("Szenzorminta: x %.3f [m/s²], y %.3f [m/s²], z %.3f [m/s²]\n", x, y, z);
    } else {
        printf("A mintavételi próba hibája: %s\n", esp_err_to_name(hiba));
    }

    esp_err_t leallitas = kx134_meres_leallitasa(szenzor);
    if (leallitas != ESP_OK) {
        printf("Hiba a készenlétre váltáskor: %s\n", esp_err_to_name(leallitas));
    }

    if (hiba != ESP_OK) {
        return hiba;
    }
    return leallitas;
}

// A mérési blokkok folyamatos beolvasása és átadása a feldolgozó feladatnak
static void blokkok_atadasa(void *argumentum)
{
    const BlokkForras *forras = argumentum;
    static MeresiBlokk uj_blokk;
    TickType_t elozo_ebredes = xTaskGetTickCount();

    for (unsigned i = 0; xEventGroupGetBits(meres_jelek) & MERES_KERVE; i++) {
        const MeresiBlokk *atadando;

        if (forras->szenzor != NULL) {
            esp_err_t hiba = kx134_blokk_olvasas(forras->szenzor, &uj_blokk);
            if (hiba != ESP_OK) {
                printf("A %u. blokk olvasási hibája: %s\n", i, esp_err_to_name(hiba));
                break;
            }
            atadando = &uj_blokk;
        } else {
            unsigned index = (i / 100) % 2;
            atadando = &forras->probablokkok[index];
        }

        if (xQueueSend(blokk_sor, atadando, 0) != pdTRUE) {
            printf("A blokkátadás leállt: a feldolgozó lemaradt a %u. blokknál.\n", i);
            break;
        }

        if (forras->szenzor == NULL) {
            xTaskDelayUntil(&elozo_ebredes, pdMS_TO_TICKS(10));
        }
    }

    xEventGroupSetBits(meres_jelek, BLOKKATADAS_LEALLT);
    vTaskDelete(NULL);
}

void app_main(void) {
    static Spektrum eredmeny;
    static MeresiBlokk szenzorblokkok[2];

    esp_err_t hiba;
    hiba = dsps_fft2r_init_fc32(NULL, CONFIG_DSP_MAX_FFT_SIZE);  // Az FFT inicializálása
    if (hiba  != ESP_OK) {
        printf( "Nem lehetséges az FFT inicializálása. Hiba = %i", hiba);
        return;
    }

    static MeresiBlokk probablokkok[2];
    tesztjel_keszites(probablokkok[0].x, MINTAK_SZAMA, 400.0f, 0.0f);
    for (int i = 0; i < 2; i++) {
        tesztjel_keszites(probablokkok[i].y, MINTAK_SZAMA, 600.0f, 0.0f);
        tesztjel_keszites(probablokkok[i].z, MINTAK_SZAMA, 1000.0f, 1.0f);
    }
    tesztjel_keszites(probablokkok[1].x, MINTAK_SZAMA, 800.0f, 1.0f);
    probablokkok[0].darab = probablokkok[1].darab = MINTAK_SZAMA;

    blokk_sor = xQueueCreate(8, sizeof(MeresiBlokk));
    if (blokk_sor == NULL) {
        puts("Nem sikerült létrehozni a mérési blokkok üzenetsorát.");
        return;
    }

    static MeresiBlokk fogadott_blokk;
    static float jel_400[MINTAK_SZAMA];
    static float jel_400_1200[MINTAK_SZAMA];

    tesztjel_keszites(jel_400, MINTAK_SZAMA, 400.0f, 0.0f);
    tesztjel_keszites(jel_400_1200, MINTAK_SZAMA, 400.0f, 1.0f);

    printf("A 400 Hz-es jel csúcsértéke: %.4f m/s²\n", csucsertek(jel_400, MINTAK_SZAMA));
    printf("A 400 + 1200 Hz-es jel csúcsértéke: %.4f m/s²\n", csucsertek(jel_400_1200, MINTAK_SZAMA));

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

    const uint8_t proba[6] = {0x00, 0x10, 0x00, 0xF0, 0x80, 0x08};

    float proba_x = kx134_gyorsulas_m_s2(proba[1], proba[0]);
    float proba_y = kx134_gyorsulas_m_s2(proba[3], proba[2]);
    float proba_z = kx134_gyorsulas_m_s2(proba[5], proba[4]);

    printf("A gyorsulások: x %.3f m/s², y %.3f m/s², z %.3f m/s²\n", proba_x, proba_y, proba_z);
    printf("Pufferpróba: %u teljes minta\n", kx134_puffer_mintak_szama(0b00000001, 0b00000010));

    static MeresiBlokk probablokk;
    const uint8_t x_felso[4] = {0x00, 0x10, 0x00, 0xF0};
    uint8_t probaminta[6] = {0, 0, 0, 0xF0, 0x80, 0x08};

    for (unsigned i = 0; i < MINTAK_SZAMA; i++) {
        probaminta[1] = x_felso[i % 4];
        minta_hozzaadasa(&probablokk, probaminta);
    }

    printf("Próbablokk darabszáma: %u\n", probablokk.darab);

    if (probablokk.darab == MINTAK_SZAMA) {
        float rms = effektiv_ertek(probablokk.x, MINTAK_SZAMA);
        float dominans = dominans_frekvencia(probablokk.x, MINTAK_SZAMA, MINTAVETEL_HZ, eredmeny.amplitudok_x);
        printf("Próbablokk: X RMS = %.3f m/s², domináns frekvencia = %.0f Hz\n", rms, dominans);
    }

    spi_device_handle_t szenzor = kx134_spi_inditasa();
    esp_err_t szenzor_hiba = kx134_azonositas(szenzor);

    if (szenzor_hiba == ESP_OK) {
        szenzor_hiba = kx134_beallitas(szenzor);
    }

    if (szenzor_hiba != ESP_OK) {
        printf("A KX134-1211 előkészítésének hibája: %s\n", esp_err_to_name(szenzor_hiba));
    }
     
    if (szenzor_hiba == ESP_OK) {
        esp_err_t proba_hiba = kx134_mintaveteli_proba(szenzor, szenzorblokkok);
        if (proba_hiba != ESP_OK) {
            printf("A KX134-1211 előkészítésének hibája: %s\n", esp_err_to_name(proba_hiba));
        } else {
            printf("A szenzorblokk elkészült: %u minta, %u minta\n", szenzorblokkok[0].darab, szenzorblokkok[1].darab);
        }        
    }

    wifi_inditasa();

    for (;;) {
        xEventGroupWaitBits(meres_jelek, MERES_KERVE, pdFALSE, pdTRUE, portMAX_DELAY);

        bool szenzoros_meres = (szenzor_hiba == ESP_OK);
        esp_err_t meresi_hiba = ESP_OK;

        if (szenzoros_meres) {
            meresi_hiba = kx134_meres_inditasa(szenzor);
            if (meresi_hiba == ESP_OK) {
                puts("A grafikon adatforrása: KX134, X tengely.");
            }
        } else {
            puts("A grafikon adatforrása: tesztjel.");
        }

        BlokkForras forras = {
            .szenzor = szenzoros_meres ? szenzor : NULL,
            .probablokkok = probablokkok
        };

        bool atadas_elindult = false;
        xQueueReset(blokk_sor);

        if (meresi_hiba == ESP_OK) {
            atadas_elindult = xTaskCreate(blokkok_atadasa, "blokk_atadas", 4096, &forras, tskIDLE_PRIORITY + 1, NULL) == pdPASS;
            if (!atadas_elindult) {
                meresi_hiba = ESP_ERR_NO_MEM;
            }
        }

        unsigned referencia_db = 0;
        float referencia_osszeg = 0.0f;
        bool elozo_elteres = false;
        int64_t max_feldolgozasi_ido_us = 0;

        for (unsigned blokk = 0; meresi_hiba == ESP_OK; blokk++) {
            if ((xEventGroupGetBits(meres_jelek) & MERES_KERVE) == 0) {
                break;
            }

            if (xQueueReceive(blokk_sor, &fogadott_blokk, pdMS_TO_TICKS(250)) != pdTRUE) {
                meresi_hiba = ESP_ERR_TIMEOUT;
                break;
            }
          
            int64_t start_us = esp_timer_get_time();
            float rms_x = effektiv_ertek(fogadott_blokk.x, fogadott_blokk.darab);
            float rms_y = effektiv_ertek(fogadott_blokk.y, fogadott_blokk.darab);
            float rms_z = effektiv_ertek(fogadott_blokk.z, fogadott_blokk.darab);
            bool spektrum_kell = (blokk % 10 == 0);

            if (spektrum_kell) {
                eredmeny.dominans_x_hz = dominans_frekvencia(fogadott_blokk.x, fogadott_blokk.darab, MINTAVETEL_HZ, eredmeny.amplitudok_x);

                eredmeny.dominans_y_hz = dominans_frekvencia(fogadott_blokk.y, fogadott_blokk.darab, MINTAVETEL_HZ, eredmeny.amplitudok_y);

                eredmeny.dominans_z_hz = dominans_frekvencia(fogadott_blokk.z, fogadott_blokk.darab, MINTAVETEL_HZ, eredmeny.amplitudok_z);
            }

            bool most_elter = elozo_elteres;

            if (isfinite(rms_x)) {
                if (referencia_db < REFERENCIA_BLOKKOK) {
                    referencia_osszeg += rms_x;
                    referencia_db++;
                    eredmeny.allapot = 'G';
                } else {
                    float referencia_rms = referencia_osszeg / (float)referencia_db;
                    float kulonbseg = fabsf(rms_x - referencia_rms);
                    if (kulonbseg > RMS_ELTERES_HATAR) {
                        most_elter = true;
                    } else {
                        most_elter = false;
                    }
                    if (most_elter) {
                        eredmeny.allapot = 'E';
                    } else {
                        eredmeny.allapot = 'R';
                    }
                }
            }
            int64_t feldolgozasi_ido_us = esp_timer_get_time() - start_us;
            if (feldolgozasi_ido_us > max_feldolgozasi_ido_us) {
                max_feldolgozasi_ido_us = feldolgozasi_ido_us;
            }

            if (most_elter != elozo_elteres) {
                if (most_elter) {
                    printf("%u. blokk: eltérés a referenciától, RMS = %.4f m/s²\n", blokk, rms_x);
                } else {
                    printf("%u. blokk: visszatérés a referenciasávba, RMS = %.4f m/s²\n", blokk, rms_x);
                }
                elozo_elteres = most_elter;
            }

            if (spektrum_kell) {
                if (isfinite(rms_x) && isfinite(rms_y) && isfinite(rms_z) && isfinite(eredmeny.dominans_x_hz) && isfinite(eredmeny.dominans_y_hz) && isfinite(eredmeny.dominans_z_hz)) {
                    eredmeny.blokk = blokk;
                    eredmeny.rms_x = rms_x;
                    xQueueOverwrite(spektrum_sor, &eredmeny);
                } else {
                    printf("Kiértékelési hiba a %u. blokkban.\n", blokk);
                }
            }

            if (blokk % 100 == 99) {
                printf("Max. RMS+FFT idő: %lld us\n", (long long)max_feldolgozasi_ido_us);
                max_feldolgozasi_ido_us = 0;
            }   
        }
        xEventGroupClearBits(meres_jelek, MERES_KERVE);

        if (atadas_elindult) {
            xEventGroupWaitBits(meres_jelek, BLOKKATADAS_LEALLT, pdTRUE, pdTRUE, portMAX_DELAY);
        }

        if (szenzoros_meres) {
            esp_err_t leallitas = kx134_meres_leallitasa(szenzor);
            if (leallitas != ESP_OK) {
                printf("A szenzor leállításának hibája: %s\n", esp_err_to_name(leallitas));
            }
        }

        if (meresi_hiba != ESP_OK) {
            printf("A szenzoros mérés megszakadt: %s\n", esp_err_to_name(meresi_hiba));
            xEventGroupClearBits(meres_jelek, MERES_KERVE);
        }

        xQueueReset(spektrum_sor);
        puts("A mérési feladat leállt.");
        xEventGroupSetBits(meres_jelek, MERES_LEALLT);
    }
}

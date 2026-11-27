/*
 * Dong ho DS1307 + bao thuc (LICH VAN NIEN) - PIC16F877A - LCD 16x2 che do 4 bit
 * Trinh bien dich: MPLAB XC8
 *
 * Noi day theo so do:
 *   LCD : RS=RD2, EN=RD1, RW=GND, D4=RD0, D5=RC2, D6=RC1, D7=RC0
 *   DS1307 : SDA=RC4, SCL=RC3 (I2C phan cung MSSP)
 *   Nut nhan (tich cuc muc thap): RB0..RB3 (K2..K5 tren so do; K1 la RESET)
 *   Coi : RD3 (muc cao = keu)     LED nen LCD : RA0 (muc cao = sang)
 *
 * Man hinh chinh : k1 = cai gio/ngay ; k4 = tat coi (neu dang keu) hoac cai bao thuc
 * Cai gio/ngay   : k1 = truong ke tiep (het truong cuoi -> luu) ; k2 tang ; k3 giam ; k4 luu va thoat
 * Cai bao thuc   : k4 = truong ke tiep (het truong cuoi -> luu) ; k2 tang ; k3 giam ; k1 luu va thoat
 */

#include <xc.h>
#include <stdint.h>

// ===================== CONFIG BITS ==========================================
#pragma config FOSC = HS        // thach anh ngoai toc do cao
#pragma config WDTE = OFF       // tat watchdog
#pragma config PWRTE = ON       // bat power-up timer
#pragma config BOREN = ON       // bat brown-out reset
#pragma config LVP = OFF        // tat low voltage programming (giai phong RB3)
#pragma config CPD = OFF        // khong bao ve data EEPROM
#pragma config WRT = OFF        // khong bao ve ghi flash
#pragma config CP = OFF         // khong bao ve code

// ===================== TAN SO THACH ANH =====================================
#define _XTAL_FREQ 20000000UL

// ===================== DINH NGHIA CHAN ======================================
#define k1   PORTBbits.RB0      // nut nhan set thoi gian
#define k2   PORTBbits.RB1      // nut nhan tang
#define k3   PORTBbits.RB2      // nut nhan giam
#define k4   PORTBbits.RB3      // nut nhan set bao thuc

#define NUT1 0x01               // mat na bit tuong ung trong PORTB
#define NUT2 0x02
#define NUT3 0x04
#define NUT4 0x08

#define coi  PORTDbits.RD3      // ngo ra kich chuong bao thuc
#define led  PORTAbits.RA0      // den nen LCD

#define LCD_RS  PORTDbits.RD2
#define LCD_EN  PORTDbits.RD1
#define LCD_D4  PORTDbits.RD0
#define LCD_D5  PORTCbits.RC2
#define LCD_D6  PORTCbits.RC1
#define LCD_D7  PORTCbits.RC0

// So vong lap cho moi nua chu ky nhay (moi vong ~15ms). Tang so nay de nhay cham hon.
#define BLINK_HALF    30
// Thoi gian coi keu toi da (giay), het thoi gian se tu tat
#define THOI_GIAN_KEU 60

// ===================== BIEN TOAN CUC ========================================
uint8_t c_g, dv_g, c_p, dv_p, c_h, dv_h, thu, c_d, dv_d, c_t, dv_t, c_n, dv_n;
uint8_t mang_tg_rtc[7];             // mang chua du lieu thoi gian cua RTC (BCD)
uint8_t h1 = 0, p1 = 0, g1 = 0;     // thoi gian bao thuc
uint8_t bt_bat = 0;                 // =1 khi da cai bao thuc (chua cai thi khong keu)
uint8_t dang_bao_thuc = 0;
uint8_t nho_giay = 0xFF;            // nho giay vua kiem tra bao thuc
uint8_t dem_keu = 0;                // dem so giay coi da keu
uint8_t rtc_nack = 0;               // 1 = lan truy cap DS1307 gan nhat khong duoc ACK

// ===================== KHAI BAO HAM =========================================
void convert_bcd(void);
void ReadRTC(uint8_t *buff);
void WriteRTC(uint8_t *buff);
void rtc_init(void);
void rtc_kiem_tra(uint8_t giay_truoc);
void chinh_gio(void);
void chinh_bt(void);
void hien_dong1(uint8_t m);
void hienthi1(uint8_t m);
void hienthi2(uint8_t m);
void kiem_tra_bao_thuc(void);

// ===================== DELAY BIEN THIEN =====================================
void delay_ms_var(uint16_t ms)
{
    while (ms--) __delay_ms(1);
}

// Cho nha nut (mat na NUT1..NUT4) roi chong doi 20ms
static void cho_nha_nut(uint8_t mask)
{
    while ((PORTB & mask) == 0);
    delay_ms_var(20);
}

// ===================== DRIVER LCD 4 BIT =====================================
static void lcd_send_nibble(uint8_t n)
{
    LCD_D4 = (n >> 0) & 1;
    LCD_D5 = (n >> 1) & 1;
    LCD_D6 = (n >> 2) & 1;
    LCD_D7 = (n >> 3) & 1;
    LCD_EN = 1;
    __delay_us(2);
    LCD_EN = 0;
    __delay_us(50);
}

void LCD_putcmd(uint8_t cmd)
{
    LCD_RS = 0;
    lcd_send_nibble(cmd >> 4);
    lcd_send_nibble(cmd & 0x0F);
    if (cmd <= 0x03) __delay_ms(2);     // lenh clear / home can ~2ms
}

void LCD_putchar(uint8_t ch)
{
    LCD_RS = 1;
    lcd_send_nibble(ch >> 4);
    lcd_send_nibble(ch & 0x0F);
}

void LCD_puts(const char *s)
{
    while (*s) LCD_putchar((uint8_t)*s++);
}

void LCD_Init(void)
{
    TRISD = 0x00;               // PORTD la ngo ra (D4, EN, RS, coi)
    TRISC &= 0xF8;              // RC0..RC2 la ngo ra (D7, D6, D5); RC3/RC4 giu cho I2C
    LCD_RS = 0;
    LCD_EN = 0;
    __delay_ms(30);
    lcd_send_nibble(0x03);
    __delay_ms(5);
    lcd_send_nibble(0x03);
    __delay_us(150);
    lcd_send_nibble(0x03);
    lcd_send_nibble(0x02);      // chuyen sang che do 4 bit
    LCD_putcmd(0x28);           // 4 bit, 2 dong, font 5x8
    LCD_putcmd(0x0C);           // bat hien thi, tat con tro
    LCD_putcmd(0x06);           // tu dong tang con tro
    LCD_putcmd(0x01);           // xoa man hinh
}

// ===================== I2C PHAN CUNG (MSSP) =================================
#define I2C_SPEED 100000UL      // DS1307 chi dam bao toi da 100kHz

static void i2c_wait(void)
{
    while ((SSPCON2 & 0x1F) || (SSPSTAT & 0x04));
}

void i2c_init(void)
{
    TRISC3 = 1;                 // SCL
    TRISC4 = 1;                 // SDA
    SSPCON  = 0x28;             // I2C master, bat MSSP
    SSPCON2 = 0x00;
    SSPADD  = (uint8_t)(_XTAL_FREQ / (4UL * I2C_SPEED)) - 1;    // = 49 -> 100kHz
    SSPSTAT = 0x80;             // SMP=1: tat slew rate control (dung cho 100kHz)
}

void i2c_start(void)   { i2c_wait(); SEN = 1; i2c_wait(); }
void i2c_restart(void) { i2c_wait(); RSEN = 1; i2c_wait(); }
void i2c_stop(void)    { i2c_wait(); PEN = 1; i2c_wait(); }

uint8_t i2c_write(uint8_t d)    // tra ve 0 neu slave ACK, 1 neu NACK
{
    i2c_wait();
    SSPBUF = d;
    i2c_wait();
    return (uint8_t)SSPCON2bits.ACKSTAT;
}

uint8_t i2c_read(uint8_t ack)   // ack=1: gui ACK, ack=0: gui NACK
{
    uint8_t d;
    i2c_wait();
    RCEN = 1;
    while (!SSPSTATbits.BF);
    d = SSPBUF;
    i2c_wait();
    ACKDT = ack ? 0 : 1;
    ACKEN = 1;
    i2c_wait();
    return d;
}

// ===================== TIEN ICH LICH ========================================
// So ngay trong thang (nam 2000..2099: nam chia het cho 4 la nam nhuan)
static uint8_t so_ngay_thang(uint8_t m, uint8_t y)
{
    static const uint8_t ng[12] = {31,28,31,30,31,30,31,31,30,31,30,31};
    if (m < 1 || m > 12) return 31;
    if (m == 2 && (y % 4) == 0) return 29;
    return ng[m - 1];
}

// Tinh thu: tra ve 1 = Chu nhat, 2 = Thu 2, ... 7 = Thu 7
static uint8_t tinh_thu(uint8_t d, uint8_t m, uint8_t y)
{
    static const uint8_t t[12] = {0,3,2,5,0,3,5,1,4,6,2,4};
    uint16_t yy = 2000 + y;
    if (m < 1 || m > 12) return 1;
    if (m < 3) yy--;
    return (uint8_t)((yy + yy / 4 - yy / 100 + yy / 400 + t[m - 1] + d) % 7) + 1;
}

// Cat ngay ve toi da cua thang/nam hien tai (dung sau khi doi thang hoac nam)
static void kep_ngay(void)
{
    uint8_t d  = c_d * 10 + dv_d;
    uint8_t mx = so_ngay_thang(c_t * 10 + dv_t, c_n * 10 + dv_n);
    if (d > mx) { d = mx; c_d = d / 10; dv_d = d % 10; }
}

// ===================== HIEN THI =============================================
static void hien_thu(uint8_t t)
{
    if (t == 1) LCD_puts("CN");
    else { LCD_putchar('T'); LCD_putchar(t + 0x30); }
}

void hien_dong1(uint8_t m)  // hien thi dong 1: TIME hh:mm:ss Tx (dung 16 ky tu)
{
    LCD_putcmd(0x80);
    LCD_puts("TIME:");
    if (m == 1) LCD_puts("__");
    else { LCD_putchar(c_h + 0x30); LCD_putchar(dv_h + 0x30); }
    LCD_putchar(':');
    if (m == 2) LCD_puts("__");
    else { LCD_putchar(c_p + 0x30); LCD_putchar(dv_p + 0x30); }
    LCD_putchar(':');
    if (m == 3) LCD_puts("__");
    else { LCD_putchar(c_g + 0x30); LCD_putchar(dv_g + 0x30); }
    LCD_putchar(' ');
    hien_thu(tinh_thu(c_d * 10 + dv_d, c_t * 10 + dv_t, c_n * 10 + dv_n));
}

void hienthi1(uint8_t m)    // hien thi / cai dat thoi gian DS1307
{
    hien_dong1(m);

    LCD_putcmd(0xC0);
    LCD_puts("DATE:");
    if (m == 4) LCD_puts("__");
    else { LCD_putchar(c_d + 0x30); LCD_putchar(dv_d + 0x30); }
    LCD_putchar('/');
    if (m == 5) LCD_puts("__");
    else { LCD_putchar(c_t + 0x30); LCD_putchar(dv_t + 0x30); }
    LCD_putchar('/');
    LCD_puts("20");
    if (m == 6) LCD_puts("__");
    else { LCD_putchar(c_n + 0x30); LCD_putchar(dv_n + 0x30); }
    LCD_putchar(' ');                           // tong dung 16 ky tu
}

void hienthi2(uint8_t m)    // hien thi gio bao thuc dang cai (dong 2)
{
    LCD_putcmd(0xC0);
    LCD_puts("ALARM: ");
    if (m == 1) LCD_puts("__");
    else { LCD_putchar(h1 / 10 + 0x30); LCD_putchar(h1 % 10 + 0x30); }
    LCD_putchar(':');
    if (m == 2) LCD_puts("__");
    else { LCD_putchar(p1 / 10 + 0x30); LCD_putchar(p1 % 10 + 0x30); }
    LCD_putchar(':');
    if (m == 3) LCD_puts("__");
    else { LCD_putchar(g1 / 10 + 0x30); LCD_putchar(g1 % 10 + 0x30); }
    LCD_putchar(' ');                           // tong dung 16 ky tu
}

// ===================== KIEM TRA BAO THUC ====================================
static void tat_coi(void)
{
    coi = 0;
    dang_bao_thuc = 0;
    dem_keu = 0;
}

// Goi ca khi chay binh thuong lan khi dang cai bao thuc
void kiem_tra_bao_thuc(void)
{
    if (nho_giay != dv_g)               // giay da thay doi
    {
        nho_giay = dv_g;

        if (dang_bao_thuc)              // tu tat sau THOI_GIAN_KEU giay
        {
            if (++dem_keu >= THOI_GIAN_KEU) tat_coi();
        }
        else if (bt_bat &&
                 h1 == (c_h * 10 + dv_h) &&
                 p1 == (c_p * 10 + dv_p) &&
                 g1 == (c_g * 10 + dv_g))
        {
            coi = 1;                    // bat coi khi den gio bao thuc
            dang_bao_thuc = 1;
            dem_keu = 0;
        }
    }
}

// ===================== MAIN =================================================
void main(void)
{
    uint8_t giay_dau;

    // --- Cau hinh port ---
    ADCON1 = 0x06;              // tat analog, PORTA/PORTE la digital
    TRISA0 = 0;                 // LED
    TRISB  = 0xFF;              // nut nhan la ngo vao
    OPTION_REGbits.nRBPU = 0;   // bat dien tro keo len noi cho PORTB
    PORTD  = 0x00;              // coi tat

    led = 1;
    LCD_Init();
    i2c_init();
    rtc_init();

    LCD_putcmd(0x80);
    LCD_puts("     NHOM 5     ");
    LCD_putcmd(0xC0);
    LCD_puts("  LICH VAN NIEN ");
    ReadRTC(&mang_tg_rtc[0]);
    convert_bcd();
    giay_dau = c_g * 10 + dv_g;
    delay_ms_var(2000);
    rtc_kiem_tra(giay_dau);     // bao loi len LCD neu DS1307 khong tra loi / khong chay
    LCD_putcmd(0x01);

    while (1)
    {
        ReadRTC(&mang_tg_rtc[0]);
        convert_bcd();
        hienthi1(0);
        kiem_tra_bao_thuc();

        if (k1 == 0)
        {
            cho_nha_nut(NUT1);
            chinh_gio();
        }
        if (k4 == 0)
        {
            cho_nha_nut(NUT4);
            if (dang_bao_thuc == 1)
                tat_coi();              // tat coi
            else
                chinh_bt();
        }
    }
}

// ===================== BCD -> THAP PHAN =====================================
// Che bit CH (giay) va bit 12/24h (gio) cua DS1307 de khong hien so sai
void convert_bcd(void)
{
    c_g  = (mang_tg_rtc[0] & 0x7F) >> 4;  dv_g = mang_tg_rtc[0] & 0x0F;
    c_p  = (mang_tg_rtc[1] & 0x7F) >> 4;  dv_p = mang_tg_rtc[1] & 0x0F;
    c_h  = (mang_tg_rtc[2] & 0x3F) >> 4;  dv_h = mang_tg_rtc[2] & 0x0F;
    thu  = mang_tg_rtc[3] & 0x07;
    c_d  = (mang_tg_rtc[4] & 0x3F) >> 4;  dv_d = mang_tg_rtc[4] & 0x0F;
    c_t  = (mang_tg_rtc[5] & 0x1F) >> 4;  dv_t = mang_tg_rtc[5] & 0x0F;
    c_n  = mang_tg_rtc[6] >> 4;           dv_n = mang_tg_rtc[6] & 0x0F;
}

// ===================== CHINH BAO THUC =======================================
// Trong luc cai: gio he thong van doc tu DS1307 va chay binh thuong,
// nut nhan khong bi chan (khong cho nha nut) nen gio khong bi dung.
void chinh_bt(void)
{
    uint8_t mode = 1, i = 0;
    uint8_t o1 = 1, o2 = 1, o3 = 1, o4 = 1;     // trang thai nut vong truoc (1 = nha)
    uint8_t n1, n2, n3, n4;                     // trang thai nut vong nay
    uint8_t thoat = 0;

    while (!thoat)
    {
        // --- Gio he thong van chay ---
        ReadRTC(&mang_tg_rtc[0]);
        convert_bcd();
        kiem_tra_bao_thuc();            // bao thuc van hoat dong khi dang cai

        // dong 1: tieu de cai bao thuc + gio thuc dang chay
        LCD_putcmd(0x80);
        LCD_puts("SET BT  ");
        LCD_putchar(c_h + 0x30); LCD_putchar(dv_h + 0x30); LCD_putchar(':');
        LCD_putchar(c_p + 0x30); LCD_putchar(dv_p + 0x30); LCD_putchar(':');
        LCD_putchar(c_g + 0x30); LCD_putchar(dv_g + 0x30);

        // dong 2: gio bao thuc dang cai, nhay cham
        if (i < BLINK_HALF) hienthi2(0);
        else                hienthi2(mode);
        i++; if (i >= 2 * BLINK_HALF) i = 0;
        delay_ms_var(10);

        // --- Doc nut theo canh nhan (khong while cho nha nut) ---
        n1 = k1; n2 = k2; n3 = k3; n4 = k4;

        // Dang keu: nhan nut bat ky chi de tat coi
        if (dang_bao_thuc && (n1 == 0 || n2 == 0 || n3 == 0 || n4 == 0))
        {
            tat_coi();
            o1 = n1; o2 = n2; o3 = n3; o4 = n4;
            continue;
        }

        if (n2 == 0 && o2 == 1)         // nhan nut tang
        {
            i = 0;
            switch (mode)
            {
                case 1: if (h1 < 23) h1++; else h1 = 0; break;
                case 2: if (p1 < 59) p1++; else p1 = 0; break;
                case 3: if (g1 < 59) g1++; else g1 = 0; break;
            }
        }
        if (n3 == 0 && o3 == 1)         // nhan nut giam
        {
            i = 0;
            switch (mode)
            {
                case 1: if (h1 > 0) h1--; else h1 = 23; break;
                case 2: if (p1 > 0) p1--; else p1 = 59; break;
                case 3: if (g1 > 0) g1--; else g1 = 59; break;
            }
        }
        if (n4 == 0 && o4 == 1)         // chuyen sang gia tri ke tiep
        {
            i = BLINK_HALF;
            mode++;
            if (mode > 3) thoat = 1;
        }
        if (n1 == 0 && o1 == 1)         // thoat
            thoat = 1;

        o1 = n1; o2 = n2; o3 = n3; o4 = n4;
    }

    bt_bat = 1;                         // da cai bao thuc -> cho phep keu
    while ((PORTB & (NUT1 | NUT4)) != (NUT1 | NUT4));   // cho nha nut truoc khi ve man hinh chinh
    delay_ms_var(20);
}

// ===================== CHINH THOI GIAN ======================================
void chinh_gio(void)
{
    uint8_t mode = 1, i = 0, t, mx;
    ReadRTC(&mang_tg_rtc[0]);
    convert_bcd();
    while (1)
    {
        if (i < BLINK_HALF) hienthi1(0);
        else                hienthi1(mode);
        i++; if (i >= 2 * BLINK_HALF) i = 0;
        delay_ms_var(10);

        if (k2 == 0)                    // nut tang
        {
            cho_nha_nut(NUT2);
            i = 0;
            switch (mode)
            {
                case 1:
                    t = c_h * 10 + dv_h;
                    if (t < 23) t++; else t = 0;
                    c_h = t / 10; dv_h = t % 10;
                    break;
                case 2:
                    t = c_p * 10 + dv_p;
                    if (t < 59) t++; else t = 0;
                    c_p = t / 10; dv_p = t % 10;
                    break;
                case 3:
                    t = c_g * 10 + dv_g;
                    if (t < 59) t++; else t = 0;
                    c_g = t / 10; dv_g = t % 10;
                    break;
                case 4:
                    mx = so_ngay_thang(c_t * 10 + dv_t, c_n * 10 + dv_n);
                    t = c_d * 10 + dv_d;
                    if (t < mx) t++; else t = 1;
                    c_d = t / 10; dv_d = t % 10;
                    break;
                case 5:
                    t = c_t * 10 + dv_t;
                    if (t < 12) t++; else t = 1;
                    c_t = t / 10; dv_t = t % 10;
                    kep_ngay();
                    break;
                case 6:
                    t = c_n * 10 + dv_n;
                    if (t < 99) t++; else t = 0;
                    c_n = t / 10; dv_n = t % 10;
                    kep_ngay();
                    break;
            }
        }
        if (k3 == 0)                    // nut giam
        {
            cho_nha_nut(NUT3);
            i = 0;
            switch (mode)
            {
                case 1:
                    t = c_h * 10 + dv_h;
                    if (t > 0) t--; else t = 23;
                    c_h = t / 10; dv_h = t % 10;
                    break;
                case 2:
                    t = c_p * 10 + dv_p;
                    if (t > 0) t--; else t = 59;
                    c_p = t / 10; dv_p = t % 10;
                    break;
                case 3:
                    t = c_g * 10 + dv_g;
                    if (t > 0) t--; else t = 59;
                    c_g = t / 10; dv_g = t % 10;
                    break;
                case 4:
                    mx = so_ngay_thang(c_t * 10 + dv_t, c_n * 10 + dv_n);
                    t = c_d * 10 + dv_d;
                    if (t > 1) t--; else t = mx;
                    c_d = t / 10; dv_d = t % 10;
                    break;
                case 5:
                    t = c_t * 10 + dv_t;
                    if (t > 1) t--; else t = 12;
                    c_t = t / 10; dv_t = t % 10;
                    kep_ngay();
                    break;
                case 6:
                    t = c_n * 10 + dv_n;
                    if (t > 0) t--; else t = 99;
                    c_n = t / 10; dv_n = t % 10;
                    kep_ngay();
                    break;
            }
        }
        if (k1 == 0)                    // nut set: chuyen gia tri
        {
            cho_nha_nut(NUT1);
            i = BLINK_HALF;
            mode++;
            if (mode > 6) break;
        }
        if (k4 == 0)                    // luu va thoat
        {
            cho_nha_nut(NUT4);
            break;
        }
    }

    thu = tinh_thu(c_d * 10 + dv_d, c_t * 10 + dv_t, c_n * 10 + dv_n);   // thu 1..7 hop le
    mang_tg_rtc[0] = (c_g << 4) | dv_g;         // bit CH = 0 -> dong ho chay
    mang_tg_rtc[1] = (c_p << 4) | dv_p;
    mang_tg_rtc[2] = (c_h << 4) | dv_h;         // che do 24h
    mang_tg_rtc[3] = thu;
    mang_tg_rtc[4] = (c_d << 4) | dv_d;
    mang_tg_rtc[5] = (c_t << 4) | dv_t;
    mang_tg_rtc[6] = (c_n << 4) | dv_n;
    WriteRTC(&mang_tg_rtc[0]);
}

// ===================== DOC / GHI DS1307 =====================================
void ReadRTC(uint8_t *buff)
{
    i2c_start();
    rtc_nack = i2c_write(0xD0); // dia chi ghi (1 = DS1307 khong tra loi)
    i2c_write(0x00);            // thanh ghi bat dau
    i2c_restart();
    i2c_write(0xD1);            // dia chi doc
    buff[0] = i2c_read(1);      // giay
    buff[1] = i2c_read(1);      // phut
    buff[2] = i2c_read(1);      // gio
    buff[3] = i2c_read(1);      // thu
    buff[4] = i2c_read(1);      // ngay
    buff[5] = i2c_read(1);      // thang
    buff[6] = i2c_read(0);      // nam (NACK ket thuc)
    i2c_stop();
}

void WriteRTC(uint8_t *buff)
{
    i2c_start();
    i2c_write(0xD0);
    i2c_write(0x00);
    i2c_write(buff[0]);
    i2c_write(buff[1]);
    i2c_write(buff[2]);
    i2c_write(buff[3]);
    i2c_write(buff[4]);
    i2c_write(buff[5]);
    i2c_write(buff[6]);
    i2c_stop();
}

// Neu DS1307 moi cap nguon (CH=1), dang o che do 12h hoac du lieu sai -> dat lai mac dinh
void rtc_init(void)
{
    uint8_t g, p, h, d, m, y;

    ReadRTC(&mang_tg_rtc[0]);
    if (rtc_nack) return;               // khong co DS1307 thi khong ghi gi ca
    convert_bcd();

    g = c_g * 10 + dv_g;
    p = c_p * 10 + dv_p;
    h = c_h * 10 + dv_h;
    d = c_d * 10 + dv_d;
    m = c_t * 10 + dv_t;
    y = c_n * 10 + dv_n;

    if ((mang_tg_rtc[0] & 0x80) || (mang_tg_rtc[2] & 0x40) ||
        g > 59 || p > 59 || h > 23 || m < 1 || m > 12 || d < 1 || d > 31 || y > 99)
    {
        mang_tg_rtc[0] = 0x00;          // 00:00:00, CH = 0
        mang_tg_rtc[1] = 0x00;
        mang_tg_rtc[2] = 0x00;
        mang_tg_rtc[3] = tinh_thu(1, 1, 26);
        mang_tg_rtc[4] = 0x01;          // 01/01/2026
        mang_tg_rtc[5] = 0x01;
        mang_tg_rtc[6] = 0x26;
        WriteRTC(&mang_tg_rtc[0]);
    }
}

// Kiem tra DS1307 sau khi khoi dong:
//  - khong ACK            -> loi day I2C / nguon / dia chi
//  - giay khong thay doi  -> thu bat lai dao dong, neu van dung thi bao loi thach anh
void rtc_kiem_tra(uint8_t giay_truoc)
{
    uint8_t s;

    ReadRTC(&mang_tg_rtc[0]);
    convert_bcd();
    if (rtc_nack)
    {
        LCD_putcmd(0x01);
        LCD_puts("LOI I2C-DS1307");
        LCD_putcmd(0xC0);
        LCD_puts("KT SDA/SCL/NGUON");
        delay_ms_var(3000);
        return;
    }

    s = c_g * 10 + dv_g;
    if (s == giay_truoc)                // giay khong chay
    {
        mang_tg_rtc[0] &= 0x7F;         // xoa bit CH roi ghi lai
        WriteRTC(&mang_tg_rtc[0]);
        delay_ms_var(1500);
        ReadRTC(&mang_tg_rtc[0]);
        convert_bcd();
        if ((uint8_t)(c_g * 10 + dv_g) == s)
        {
            LCD_putcmd(0x01);
            LCD_puts("RTC KHONG CHAY");
            LCD_putcmd(0xC0);
            LCD_puts("KT THACH ANH 32K");
            delay_ms_var(3000);
        }
    }
}

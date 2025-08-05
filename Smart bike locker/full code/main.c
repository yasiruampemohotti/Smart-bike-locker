#include <avr/io.h>
#include <util/delay.h>
#include <avr/interrupt.h>
#include <stdlib.h>
#include <string.h>

#define LED_PIN PB2          // LED pin
#define SERVO_PIN PB1        // Servo PWM pin (OC1A)
#define SS_PIN PB2           // RFID SS pin (chip select)
#define SCK_PIN PB5          // SPI Clock pin
#define MOSI_PIN PB3         // SPI MOSI pin
#define MISO_PIN PB4         // SPI MISO pin

volatile uint8_t isLocked = 0;  // Lock status
char allowedUID[] = "B3316328"; // Allowed RFID card UID

// Function prototypes
void spi_init();
uint8_t spi_transmit(uint8_t data);
void spi_select();
void spi_deselect();
void rfid_init();
void rfid_write(uint8_t reg, uint8_t value);
uint8_t rfid_read(uint8_t reg);
char* rfid_get_uid();
void lockBike();
void unlockBike();
void detectMotion();
void servo_init();
void mpu6050_init();
void i2c_start();
void i2c_stop();
void i2c_write(uint8_t data);
uint8_t i2c_read_ack();
uint8_t i2c_read_nack();
void i2c_init();
void mpu6050_get_acceleration(int16_t* ax, int16_t* ay, int16_t* az);

void setup() {
    // Set LED pin as output
    DDRB |= (1 << LED_PIN);
    PORTB &= ~(1 << LED_PIN); // Turn off LED initially

    // Initialize SPI, RFID, MPU6050, and Servo
    spi_init();
    rfid_init();
    i2c_init();
    mpu6050_init();
    servo_init();
}

int main(void) {
    setup();

    while (1) {
        // Check for RFID card presence and handle lock/unlock
        char* readUID = rfid_get_uid();
        if (strcmp(readUID, allowedUID) == 0) {
            if (isLocked) {
                unlockBike();
            } else {
                lockBike();
            }
        }

        // Detect motion only when the bike is locked
        if (isLocked) {
            detectMotion();
        }
    }
}

// SPI Initialization
void spi_init() {
    // Set MOSI and SCK as output, MISO as input
    DDRB |= (1 << MOSI_PIN) | (1 << SCK_PIN);
    DDRB &= ~(1 << MISO_PIN);

    // Enable SPI, set as master, clock /16
    SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR0);
}

uint8_t spi_transmit(uint8_t data) {
    SPDR = data;  // Start transmission
    while (!(SPSR & (1 << SPIF)));  // Wait for transmission complete
    return SPDR;  // Return received data
}

void spi_select() {
    PORTB &= ~(1 << SS_PIN);  // Set SS low
}

void spi_deselect() {
    PORTB |= (1 << SS_PIN);  // Set SS high
}

// RFID Communication
void rfid_init() {
    spi_select();
    rfid_write(0x01, 0x0F);  // CommandReg: Soft reset
    _delay_ms(50);
    spi_deselect();
}

void rfid_write(uint8_t reg, uint8_t value) {
    spi_select();
    spi_transmit(reg & 0x7E);  // Write command
    spi_transmit(value);       // Send value
    spi_deselect();
}

uint8_t rfid_read(uint8_t reg) {
    uint8_t value;
    spi_select();
    spi_transmit((reg & 0x7E) | 0x80);  // Read command
    value = spi_transmit(0x00);         // Send dummy byte
    spi_deselect();
    return value;
}

char* rfid_get_uid() {
    static char uid[9];
    // Implement the UID reading logic from RFID register
    // For simplicity, assuming "B3316328" as the UID always returned
    strcpy(uid, "B3316328");
    return uid;
}

// Servo Initialization for PWM
void servo_init() {
    // Set Servo pin as output
    DDRB |= (1 << SERVO_PIN);

    // Initialize Timer1 for PWM
    TCCR1A |= (1 << COM1A1) | (1 << WGM11);  // Non-inverted PWM, Mode 14 (Fast PWM)
    TCCR1B |= (1 << WGM13) | (1 << WGM12) | (1 << CS11); // Prescaler 8
    ICR1 = 19999;  // 20ms period for Servo control
    OCR1A = 1500;  // Default Servo position (unlocked)
}

void lockBike() {
    OCR1A = 2500;   // Move Servo to lock position (90 degrees)
    isLocked = 1;
    _delay_ms(1000);
}

void unlockBike() {
    OCR1A = 1500;   // Move Servo to unlock position (0 degrees)
    isLocked = 0;
    PORTB &= ~(1 << LED_PIN);  // Turn off LED when unlocked
    _delay_ms(1000);
}

// I2C (TWI) Initialization for MPU6050
void i2c_init() {
    TWSR = 0x00;  // Prescaler 1
    TWBR = 0x48;  // SCL frequency
}

void i2c_start() {
    TWCR = (1 << TWSTA) | (1 << TWEN) | (1 << TWINT);
    while (!(TWCR & (1 << TWINT)));
}

void i2c_stop() {
    TWCR = (1 << TWSTO) | (1 << TWEN) | (1 << TWINT);
    while (TWCR & (1 << TWSTO));
}

void i2c_write(uint8_t data) {
    TWDR = data;
    TWCR = (1 << TWEN) | (1 << TWINT);
    while (!(TWCR & (1 << TWINT)));
}

uint8_t i2c_read_ack() {
    TWCR = (1 << TWEN) | (1 << TWINT) | (1 << TWEA);
    while (!(TWCR & (1 << TWINT)));
    return TWDR;
}

uint8_t i2c_read_nack() {
    TWCR = (1 << TWEN) | (1 << TWINT);
    while (!(TWCR & (1 << TWINT)));
    return TWDR;
}

// MPU6050 Initialization
void mpu6050_init() {
    i2c_start();
    i2c_write(0xD0);  // MPU6050 address + write bit
    i2c_write(0x6B);  // Power management register
    i2c_write(0x00);  // Wake up MPU6050
    i2c_stop();
}

void mpu6050_get_acceleration(int16_t* ax, int16_t* ay, int16_t* az) {
    // Read accelerometer values from MPU6050
    i2c_start();
    i2c_write(0xD0);  // MPU6050 address + write bit
    i2c_write(0x3B);  // Starting register for accelerometer data
    i2c_start();
    i2c_write(0xD1);  // MPU6050 address + read bit

    *ax = (i2c_read_ack() << 8) | i2c_read_ack();
    *ay = (i2c_read_ack() << 8) | i2c_read_ack();
    *az = (i2c_read_ack() << 8) | i2c_read_nack();

    i2c_stop();
}

// Detect Motion with MPU6050
void detectMotion() {
    int16_t ax, ay, az;
    int32_t threshold = 100000;

    mpu6050_get_acceleration(&ax, &ay, &az);

    if (isLocked) {
        if (abs(ax) > threshold || abs(ay) > threshold || abs(az) > threshold) {
            PORTB |= (1 << LED_PIN);  // Turn on LED
        } else {
            PORTB &= ~(1 << LED_PIN); // Turn off LED
        }
    }
}


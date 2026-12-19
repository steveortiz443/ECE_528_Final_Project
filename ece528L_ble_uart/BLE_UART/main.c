/**
 * @file main.c
 *
 * @brief Main source code for the BLE_UART program.
 *
 * This file contains the main entry point for the BLE_UART program,
 * which is used to demonstrate the BLE_UART driver.
 *
 * It interfaces with the Adafruit Bluefruit LE UART Friend Bluetooth Low Energy (BLE) module, which uses the UART communication protocol.
 *  - Product Link: https://www.adafruit.com/product/2479
 *
 * @note For more information regarding the Enhanced Universal Serial Communication Interface (eUSCI),
 * refer to the MSP432Pxx Microcontrollers Technical Reference Manual
 *
 * @author Steve Ortiz
 *
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>

#include "msp.h"
#include "inc/Clock.h"
#include "inc/CortexM.h"
#include "inc/GPIO.h"
#include "inc/EUSCI_A0_UART.h"
#include "inc/Motor.h"
#include "inc/BLE_UART.h"
#include "inc/SysTick_Interrupt.h"

#define BASE_PWM_COUNTS       4500u
#define INSIDE_WHEEL_MIN      0.45f
#define STEERING_SIGN         1.0f  /* Change to -1.0f if steering is reversed. */
#define DEAD_BAND_DEG         5.0f
#define FULL_STEER_DEG       35.0f
#define STEERING_FILTER       0.40f
#define MOTION_TIMEOUT_MS   400u
#define PACKET_GAP_MS        40u
#define UART_RX_READY        0x01u
#define UART_RX_ERROR        0x04u

static volatile uint32_t milliseconds;

static volatile float accel_x_g;
static volatile float accel_y_g;
static volatile float accel_z_g;
static volatile float steering_deg;

static uint8_t packet[19];
static uint8_t packet_used;
static uint8_t packet_length;
static uint32_t last_byte_ms;
static uint32_t last_motion_ms;
static bool have_motion_sample;
static bool calibrated;
static bool driving;
static float measured_angle_deg;
static float neutral_angle_deg;
static float filtered_angle_deg;



// Initialize constant PWM duty cycle values for the motors
#define PWM_Nominal 3000

void Process_BLE_UART_Data(char BLE_UART_Buffer[]){
    if (Check_BLE_UART_Data(BLE_UART_Buffer, "RGB LED GREEN")){
        LED2_Output(RGB_LED_GREEN);
    }
    else if (Check_BLE_UART_Data(BLE_UART_Buffer, "RGB LED OFF")){
        LED2_Output(RGB_LED_OFF);
    }
    else{
        printf("BLE UART Command Not Found\n");
    }
}

void Fixed_Byte_Transmission(void){
    BLE_UART_OutChar(0xAA);
    Clock_Delay1ms(1000);
    BLE_UART_OutChar(0x55);
    Clock_Delay1ms(1000);
    BLE_UART_OutChar(0xFF);
    Clock_Delay1ms(1000);
    BLE_UART_OutChar(0x00);
    Clock_Delay1ms(1000);
}

void Transmission_Via_PMODSWT(uint8_t switch_status)
{
    switch(switch_status)
    {
        case 0x01:
        {
            BLE_UART_OutChar(0xAA);
            Clock_Delay1ms(1000);
            break;
        }

        case 0x02:
        {
            BLE_UART_OutChar(0x10);
            Clock_Delay1ms(1000);
            break;
        }

        case 0x04:
        {
            BLE_UART_OutChar(0xF0);
            Clock_Delay1ms(1000);
            break;
        }

        case 0x08:
        {
            BLE_UART_OutChar(0x0F);
            Clock_Delay1ms(1000);
            break;
        }

        default:
        {
            BLE_UART_OutChar(0x00);
            Clock_Delay1ms(1000);
        }
    }
}

void SysTick_Handler(void)
{
    ++milliseconds;
}

static float DecodeFloat32LE(const uint8_t *bytes)
{
    const uint32_t bits = (uint32_t)bytes[0]
                        | ((uint32_t)bytes[1] << 8)
                        | ((uint32_t)bytes[2] << 16)
                        | ((uint32_t)bytes[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void StopDriving(void)
{
    driving = false;
    Motor_Stop();
}

static void UpdateSteering(void)
{
    float error_deg = measured_angle_deg - neutral_angle_deg;

    /* Use the shortest signed difference across the +/-180 degree seam. */
    if (error_deg > 180.0f) {
        error_deg -= 360.0f;
    } else if (error_deg < -180.0f) {
        error_deg += 360.0f;
    }

    error_deg *= STEERING_SIGN;
    filtered_angle_deg += STEERING_FILTER * (error_deg - filtered_angle_deg);
    steering_deg = filtered_angle_deg;

    if (!driving) {
        return;
    }

    float amount = (fabsf(filtered_angle_deg) - DEAD_BAND_DEG)
                     / (FULL_STEER_DEG - DEAD_BAND_DEG);
    if (amount < 0.0f) {
        amount = 0.0f;
    } else if (amount > 1.0f) {
        amount = 1.0f;
    }

    uint16_t inside = (uint16_t)(BASE_PWM_COUNTS *
                               (1.0f - (1.0f - INSIDE_WHEEL_MIN) * amount));
    if (filtered_angle_deg >= 0.0f) {
        Motor_Forward(BASE_PWM_COUNTS, inside);
    } else {
        Motor_Forward(inside, BASE_PWM_COUNTS);
    }
}

static void HandleAccelerometer(uint32_t now)
{
    float x = DecodeFloat32LE(&packet[2]);
    float y = DecodeFloat32LE(&packet[6]);
    float z = DecodeFloat32LE(&packet[10]);
    float xy_squared = x * x + y * y;

    accel_x_g = x;
    accel_y_g = y;
    accel_z_g = z;

    /* Reject readings with too little in-plane gravity or large acceleration. */
    if (!isfinite(x) || !isfinite(y) || !isfinite(z) ||
        xy_squared < 0.25f || xy_squared + z * z > 4.0f) {
        have_motion_sample = false;
        StopDriving();
        return;
    }

    /* Portrait X is approximately vertical when held upright in landscape. */
    measured_angle_deg = atan2f(y, x) * 57.2957795f;
    last_motion_ms = now;
    have_motion_sample = true;
    if (calibrated) {
        UpdateSteering();
    }
}

static void HandleButton(void)
{
    uint8_t id = packet[2];
    uint8_t state = packet[3];
    if (id == '1' && state == '1' && have_motion_sample && !driving) {
        neutral_angle_deg = measured_angle_deg;
        filtered_angle_deg = 0.0f;
        steering_deg = 0.0f;
        calibrated = true;
        LED2_Output(RGB_LED_GREEN);
    } else if ((id == '5' && state == '0') || (id == '6' && state == '1')) {
        StopDriving();
    } else if (id == '5' && state == '1' && calibrated && have_motion_sample) {
        /* The next valid accelerometer sample applies PWM. */
        driving = true;
    }
}

static uint8_t PacketLength(uint8_t type)
{
    switch (type) {
        case 'B': return 5;
        case 'C': return 6;
        case 'A':
        case 'G':
        case 'L':
        case 'M': return 15;
        case 'Q': return 19;
        default:  return 0;
    }
}

static void FeedControllerByte(uint8_t byte, uint32_t now)
{
    if (packet_used == 0) {
        if (byte == '!') {
            packet[packet_used++] = byte;
            last_byte_ms = now;
        }
        return;
    }

    last_byte_ms = now;
    if (packet_used == 1) {
        packet_length = PacketLength(byte);
        if (packet_length == 0) {
            /* A second '!' can start the next candidate header. */
            packet_used = (byte == '!') ? 1 : 0;
            return;
        }
    }

    /* Inside a known frame, every byte is data, even 0x21 and 0x00. */
    packet[packet_used++] = byte;
    if (packet_used != packet_length) {
        return;
    }
    packet_used = 0;

    uint8_t sum = 0;
    for (uint8_t i = 0; i < packet_length; ++i) {
        sum = (uint8_t)(sum + packet[i]);
    }
    if (sum != 0xFFu) {
        if (driving) {
            StopDriving();
        }
        return;
    }

    if (packet[1] == 'A') {
        HandleAccelerometer(now);
    } else if (packet[1] == 'B') {
        HandleButton();
    }
}

static void ServiceController(void)
{
    uint32_t now = milliseconds;
    if (have_motion_sample && (uint32_t)(now - last_motion_ms) >= MOTION_TIMEOUT_MS) {
        have_motion_sample = false;
        StopDriving();
    }

    if (packet_used != 0 && (uint32_t)(now - last_byte_ms) >= PACKET_GAP_MS) {
        packet_used = 0;
        if (driving) {
            StopDriving();
        }
    }

    /* Poll RX without waiting so timeout checks run even during a disconnect. */
    if ((EUSCI_A3->IFG & UART_RX_READY) != 0) {
        uint16_t status = EUSCI_A3->STATW;
        uint8_t byte = (uint8_t)EUSCI_A3->RXBUF;
        if ((status & UART_RX_ERROR) != 0) {
            packet_used = 0;
            have_motion_sample = false;
            StopDriving();
        } else {
            FeedControllerByte(byte, now);
        }
    }
}

//void BLE_UART_InPacket(char *buffer_pointer, uint16_t buffer_size)
//{ int length = 0;
//int string_size = 0;
//
//// Read the last received data from the UART Receive Buffer
//char character = BLE_UART_InChar();
//
//// Check if the received character is a carriage return. Otherwise,
//// if it is a valid character, then store it in BLE_UART_Buffer in Main.
//// FOr each valid character, increment the string_size variable which will
//// indicate how many characters have been detected from the BLE UART Module
//while(character != 0x21){
//    //Remove the character from the buffer if the received character is a backspace character
//    if (character == BS){
//        if (length){
//            buffer_pointer--;
//            length--;
//            BLE_UART_OutChar(BS);
//        }
//    }
//    // Otherwise, if there are more characters to be read, store them in the buffer
//    else if (length < buffer_size){
//        *buffer_pointer = character;
//        buffer_pointer++;
//        length++;
//        string_size++;
//    }
//    character = BLE_UART_InChar();
//}
//
//*buffer_pointer = 0;
//
//return string_size;
//}

//void Process_BLE_UART_Data(char BLE_UART_Buffer[]){
//    if (Check_BLE_UART_Data(BLE_UART_Buffer, "RGB LED GREEN")){
//        LED2_Output(RGB_LED_GREEN);
//    }
//    else if (Check_BLE_UART_Data(BLE_UART_Buffer, "RGB LED OFF")){
//        LED2_Output(RGB_LED_OFF);
//    }
//    else{
//        printf("BLE UART Command Not Found\n");
//    }
//}
void Decode_Controller_Packet()
{
    char character = BLE_UART_InChar();
    if(character == '!'){
        character = BLE_UART_InChar();
        if(character == 'B'){
            character = BLE_UART_InChar();
            char character2 = BLE_UART_InChar();
            if(character2 == '1'){
                switch(character)
                    {
                        case '5':{
                            Motor_Forward(4500, 4500);
                            break;
                        }
                        case '6':{
                            Motor_Backward(4500, 4500);
                            break;
                        }
                        case '7':{
                            Motor_Left(4500, 4500);
                            break;
                        }
                        case '8':{
                            Motor_Right(4500, 4500);
                            break;
                        }
                    }
            }
            else if(character2 == '0'){
                Motor_Stop();
                return;
            }
            else{
                Motor_Stop();
                return;
            }
        }
        else{
            return;
        }
    }
    else{
        return;
    }
}

int main(void)
{
    // Ensure that interrupts are disabled during initialization
    DisableInterrupts();

    // Initialize the 48 MHz Clock
    Clock_Init48MHz();

    // Initialize the RGB LED on the MSP432 microcontroller
    LED2_Init();
    LED2_Output(RGB_LED_OFF);

    // Initialize the PMOD SWT module
    PMOD_SWT_Init();

    // Initialize the EUSCI_A0_UART module
    EUSCI_A0_UART_Init_Printf();

    // Initialize the Adafruit Bluefruit LE UART Friend module
    BLE_UART_Init();

    EUSCI_A3->IE &= ~0x03u;

    // Initialize the DC motors
    Motor_Init();
    Motor_Stop();

    // Initialize a Buffer that will be used to receive command string from the BLE module
    char BLE_UART_Buffer[BLE_UART_BUFFER_SIZE] = {0};

    // Enable the interrupts used by the modules
    EnableInterrupts();

    // Provide a short delay after initialization and reset the BLE module
    Clock_Delay1ms(1000);
    BLE_UART_Reset();
    SysTick_Interrupt_Init(SYSTICK_INT_NUM_CLK_CYCLES, SYSTICK_INT_PRIORITY);

    // Send a message to the BLE module to check if the connection is stable
    BLE_UART_OutString("BLE UART Active\r\n");
    Clock_Delay1ms(1000);


//    while(1)
    for (;;)
    {
        // Initial Transmission check


//        int string_size = BLE_UART_InString(BLE_UART_Buffer, BLE_UART_BUFFER_SIZE);

//        printf("BLE UART Data: ");

//        for (int i = 0; i < string_size; i++){
//            printf("%c", BLE_UART_Buffer[i]);
//        }

//        printf("\n");

//        Process_BLE_UART_Data(BLE_UART_Buffer);

//        6.1 Part A
//        Fixed_Byte_Transmission();

//       6.1 Part B
//        uint8_t switch_status = Get_PMOD_SWT_Status();
//        Transmission_Via_PMODSWT(switch_status);
//        Clock_Delay1ms(100);

//       6.2 Arrow Button Motor Control
//        Decode_Controller_Packet();

        ServiceController();

    }
}

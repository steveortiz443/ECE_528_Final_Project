/**
 * @file BLE_UART.c
 *
 * @brief Source code for the BLE_UART driver.
 *
 * This file contains the function definitions for the BLE_UART driver.
 *
 * It interfaces with the Adafruit Bluefruit LE UART Friend Bluetooth Low Energy (BLE) module, which uses the UART communication protocol.
 *  - Product Link: https://www.adafruit.com/product/2479
 *
 * The following connections must be made:
 *  - BLE UART MOD  (Pin 1)     <-->  MSP432 LaunchPad Pin P1.6
 *  - BLE UART CTS  (Pin 2)     <-->  MSP432 LaunchPad GND
 *  - BLE UART TXO  (Pin 3)     <-->  MSP432 LaunchPad Pin P9.6 (PM_UCA3RXD)
 *  - BLE UART RXI  (Pin 4)     <-->  MSP432 LaunchPad Pin P9.7 (PM_UCA3TXD)
 *  - BLE UART VIN  (Pin 5)     <-->  MSP432 LaunchPad VCC (3.3V)
 *  - BLE UART RTS  (Pin 6)     <-->  Not Connected
 *  - BLE UART GND  (Pin 7)     <-->  MSP432 LaunchPad GND
 *  - BLE UART DFU  (Pin 8)     <-->  Not Connected
 *
 * @note For more information regarding the Enhanced Universal Serial Communication Interface (eUSCI),
 * refer to the MSP432Pxx Microcontrollers Technical Reference Manual
 *
 * @author
 *
 */

#include "../inc/BLE_UART.h"

void BLE_UART_Init()
{
    // Configure pins P9.6 (PM_UCA3RXD) and P9.7 (PM_UCA3TXD) to use the primary module function
    // by setting BIts 7 and 6 in the SEL0 register for P9
    // and clearing Bits 7 and 6 in the SEL1 register for P9
    P9->SEL0 |= 0xC0;
    P9->SEL1 &= ~0xC0;

    // COnfigure P1.6 as an output GPIO (Mode Select)
    // Clear Bit 6 of the SEL0 and Sel1 registers for P1
    // Set Bit 6 of the DIR register for P1
    P1->SEL0 &= ~0x40;
    P1->SEL1 &= ~0x40;
    P1->DIR |= 0x40;

    // Hold the EUSCI_A3 module in the reset state by setting the
    // UCSWRST bit (Bit 0) in the CTLW0 register
    EUSCI_A3->CTLW0 |= 0x01;

    // Clear all of the bits in the Modulation COntrol WOrd (MCTLW) register
    EUSCI_A3->MCTLW &= ~0xFF;

    //Disable the parity bit by clearing the UCPEN bit (Bit 15) in the CTLWO register
    EUSCI_A3->CTLW0 &= ~0x8000;

    // Select odd parity for the parity bit by clearing the UCPAR bit (Bit 14) in the CTLW0 register
    // Note that the UCPAR bit is not used when parity is disabled
    EUSCI_A3->CTLW0 &= ~0x4000;

    // Set the bit order to Least SIgnificant Bit (LSB) first by clearing the UCMSB bit (Bit 13) in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x2000;

    // Select 8-bit character length by clearing the UC7BIT bit (Bit 12) in the CTLW0register
    EUSCI_A3->CTLW0 &= ~0x1000;

    // Select one stop bit by clearing the USCPB bit (Bit 11) in the CTLWW0 register
    EUSCI_A3->CTLW0 &= ~0x0800;

    // Enable UART mode by writing 00b to the UCMODEx field (Bits 10-9) in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x0600;

    // Disable synchronous mode by clearing the UCSYNC bit (Bit 8) in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x0100;

    // Configure the EUSCI_A3 module to use SMCLK as the clock source by
    // writing a value of 11b to the UCSSELx field (Bits 7 to 6) in the CTLW0 register
    EUSCI_A3->CTLW0 |= 0x00C0;

    // Set the baud rate value by writing to the UCBRx field (Bits 15 to 0)
    // in the BRW register
    // N = (Clock Frequency) / (Baud Rate) = (12,000,000 / 9600) = 1250
    // Use only the integer part, so N = 1250
    EUSCI_A3->BRW |= 1250;

    // Disable the following interrupts by clearing the
    // corresponding bits in the IE register:
    // - Transmit Complete Interrupt (UCTXCPTIE, Bit 3)
    // - Start Bit Interrupt (UCSTTIE, Bit 2)
    EUSCI_A3->IE &= ~0x0C;

    // Enable the following interrupts by setting the
    // corresponding bits in the IE register
    // - Transmit Interrupt (UCTXIE, Bit 1)
    // - Recieve Interrupt (UCRXIE, Bit 0)
    EUSCI_A3->IE |= 0x03;

    // Release the EUSCI_A3 module from the reset state by clearing the
    // UCSWRT bit (Bit 0) in the CTLW0 register
    EUSCI_A3->CTLW0 &= ~0x01;

}

uint8_t BLE_UART_InChar()
{
    // Check the Receive Interrupt flag (UCRXIFG, Bit 0)
    // in the IFG register and wait if the flag is not set
    // If the UCRXIFG is set, then the Receive BUffer (UCAxRXBUF) has
    // received a complete character
    while ((EUSCI_A3->IFG & 0x01) == 0);

    // Return the data from the Receive Buffer (UCAxRXBUF)
    // Reading the UCAxRXBUF will reset the UCRXIFG flag
    return EUSCI_A3->RXBUF;
}

void BLE_UART_OutChar(uint8_t data)
{
    // Check the Transmit Interrupt flag (UCTXIFG, Bit 1)
    // in the IFG register and wait if the flag is not set
    // If the UCTXIFG is set, then the Transmit BUffer (UCAxTXBUF) is empty
    while ((EUSCI_A3->IFG & 0x02) == 0);

    // Write the data to the Transmit Buffer (UCAxTXBUF)
    // Writing the UCAxTXBUF will reset the UCTXIFG flag
    EUSCI_A3->TXBUF = data;
}

int BLE_UART_InString(char *buffer_pointer, uint16_t buffer_size)
{
    int length = 0;
    int string_size = 0;

    // Read the last received data from the UART Receive Buffer
    char character = BLE_UART_InChar();

    // Check if the received character is a carriage return. Otherwise,
    // if it is a valid character, then store it in BLE_UART_Buffer in Main.
    // FOr each valid character, increment the string_size variable which will
    // indicate how many characters have been detected from the BLE UART Module
    while(character != LF){
        //Remove the character from the buffer if the received character is a backspace character
        if (character == BS){
            if (length){
                buffer_pointer--;
                length--;
                BLE_UART_OutChar(BS);
            }
        }
        // Otherwise, if there are more characters to be read, store them in the buffer
        else if (length < buffer_size){
            *buffer_pointer = character;
            buffer_pointer++;
            length++;
            string_size++;
        }
        character = BLE_UART_InChar();
    }

    *buffer_pointer = 0;

    return string_size;
}

void BLE_UART_OutString(char *pt)
{
    while(*pt){
        BLE_UART_OutChar(*pt);
        pt++;
    }
}

uint8_t Check_BLE_UART_Data(char BLE_UART_Data_Buffer[], char *data_string)
{
    if (strstr(BLE_UART_Data_Buffer, data_string) != NULL){
        return 0x01;
    }
    else {
        return 0x00;
    }
}

void BLE_UART_Reset()
{
    // Switch to CMD mode by setting the MOD pin (P1.6) to 1
    P1->OUT |= 0x40;
    Clock_Delay1ms(1000);

    // Send the system reset command by sending the "ATZ" string
    // to the BLE UART module
    BLE_UART_OutString("ATZ\r\n");
    Clock_Delay1ms(3000);

    // Switch back to DATA mode by clearing the MOD pin (P1.6) to 0
    P1->OUT &= ~0x40;
}

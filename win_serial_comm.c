#include "win_serial_comm.h"


/* -------------------------------------------------- */
/* Serial Comm. Initialization for Windows.           */
/* -------------------------------------------------- */
void initSioWin(HANDLE hSerial)
{
    COMMTIMEOUTS timeouts = {0};
    DCB dcbSerialParams = {0};

    dcbSerialParams.DCBlength = sizeof(dcbSerialParams);

    if (!GetCommState(hSerial, &dcbSerialParams))
        printf("error getting state\n");

    dcbSerialParams.BaudRate = BAUDRATE;
    dcbSerialParams.ByteSize = 8;
    dcbSerialParams.StopBits = ONESTOPBIT;
    dcbSerialParams.Parity   = NOPARITY;

    if (!SetCommState(hSerial, &dcbSerialParams))
        printf("error setting state\n");

    timeouts.ReadIntervalTimeout         = 50;
    timeouts.ReadTotalTimeoutConstant    = 50;
    timeouts.ReadTotalTimeoutMultiplier  = 10;
    timeouts.WriteTotalTimeoutConstant   = 50;
    timeouts.WriteTotalTimeoutMultiplier = 10;

    if (!SetCommTimeouts(hSerial, &timeouts))
        printf("error setting timeout state\n");
}


/* -------------------------------------------------- */
/* Open Port Helper for Windows.                      */
/* Using port name.                                   */
/* -------------------------------------------------- */
HANDLE openPortWin(const char* portName)
{
    HANDLE hSerial = CreateFile(
        portName,
        GENERIC_READ | GENERIC_WRITE,
        0,
        0,
        OPEN_EXISTING,
        FILE_ATTRIBUTE_NORMAL,
        0
    );

    if (hSerial == INVALID_HANDLE_VALUE) {
        printf("Error opening %s\n", portName);
        return INVALID_HANDLE_VALUE;
    }

    initSioWin(hSerial);
    return hSerial;
}


/* -------------------------------------------------- */
/* Write a byte to the serial port for Windows.       */
/* Using serial handle and char to write.             */
/* -------------------------------------------------- */
int writeByteWin(HANDLE hSerial, char byte)
{
    DWORD dwBytesWritten = 0;

    if (!WriteFile(hSerial, &byte, 1, &dwBytesWritten, NULL)) {
        printf("error writing byte\n");
        return 1;
    }

    printf("Written: %c\n", byte);
    return 0;
}


/* -------------------------------------------------- */
/* Read a byte from the serial port for Windows.      */
/* Using serial handle and pointer to char.           */
/* -------------------------------------------------- */
int readByteWin(HANDLE hSerial, char *byte)
{
    DWORD dwBytesRead = 0;

    if (!ReadFile(hSerial, byte, 1, &dwBytesRead, NULL) || dwBytesRead == 0)
        return 1;

    printf("Read: %c\n", *byte);
    return 0;
}

/* -------------------------------------------- */
/* Close Port for Windows.                      */
/* -------------------------------------------- */
void closePortWin(HANDLE hSerial)
{
    CloseHandle(hSerial);
}

/* -------------------------------------------------- */
/* Send and Receive a byte.                           */
/* Used for robot communication.                      */
/* Makes use of portname and character                */
int SendAndReceive(const char* portName, char cmd)
{
    HANDLE hSerial = openPortWin(portName);
    if (hSerial == INVALID_HANDLE_VALUE)
        return 1;

    char received;

    writeByteWin(hSerial, cmd);

    if (readByteWin(hSerial, &received) == 0)
        printf("Response received: %c\n", received);
    else
        printf("No response\n");

    closePortWin(hSerial);
    return 0;
}


/* -------------------------------------------------- */
/* Send Frequency to charging station, port already   */
/* opened in main.                                    */
/* Needs serial handle and frequency as arguments.    */
/* -------------------------------------------------- */
int SendFrequencyWin(HANDLE hSerial, int freq){
    // make sure frequency is in valid range
    if (freq < 80000 || freq > 120000){
        printf("Frequency out of range, cannot configure inverter with that value.");
        return 1;
    }

    // make char array and store frequency in it
    char Buffer[7];
    snprintf(Buffer, sizeof(Buffer), "%d", freq);
    // send first part of frequency setting sequence while checking for error
    char PreFreq[5] = {'F', 'R', 'E', 'Q', ':'};
    int i=0;
    for (i=0; i<5; i++){
        if (writeByteWin(hSerial, PreFreq[i])){
            return 1;
        }
    }
    // send the frequency value as char while checking for error
    for(i=0; Buffer[i]!='\0'; i++){
        if (writeByteWin(hSerial, Buffer[i])){
            return 1;
        }
    }
    // terminate sending sequence while checking for error
    if (writeByteWin(hSerial, '\n')){
        return 1;
    }


    return 0;
}

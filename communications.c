#include <stdio.h>
#include <stdlib.h>
#include <windows.h>
#include "win_serial_comm.h"
#include "communications.h"
#include "consts.h"

static char unread_byte = 0;

void unget_robot_response(char c) {
    unread_byte = c;
}

// command communication
char get_robot_response(HANDLE h_serial) {
    if (unread_byte != 0) {
        char response = unread_byte;
        unread_byte = 0;
        return response;
    }

    if (h_serial == INVALID_HANDLE_VALUE) {
        printf("Enter robot response [ H=Handshake | A=Ack | D=Done | W=Wall Seen | O=Hit Obstacle | E=Error ]: ");
        char response;
        scanf(" %c", &response);
        return response;
    }

    char response = 0;
    while (readByteWin(h_serial, &response)) {
        Sleep(TIME_BETWEEN_CHECKS_MS);
    }
    printf("Received response: %c\n", response);
    return response;
}

void send_to_robot(HANDLE h_serial, char cmd) {
    printf(">>> SEND TO ROBOT: %c ", cmd);
    if (cmd == 'f') printf("(Go Straight)\n");
    if (cmd == 'l') printf("(Turn Left)\n");
    if (cmd == 'r') printf("(Turn Right)\n");
    if (cmd == 'b') printf("(Reverse)\n");
    if (cmd == 'u') printf("(U-Turn)\n");
    if (cmd == 'x') printf("(Exit Node)\n");

    if (h_serial != INVALID_HANDLE_VALUE) {
        writeByteWin(h_serial, cmd);
    }
}

void send_command_sequence(HANDLE h_serial, char cmd) {
    if (cmd == 'l' || cmd == 'r') {
        send_to_robot(h_serial, 'x'); // send exit node command for turns
        printf("SEND X\n");
    }
    send_to_robot(h_serial, cmd);
}

// setup communication
HANDLE setup_serial_connection(const char *port_name) {
    if (strcmp(port_name, "sim") == 0) {
        printf("Running in Simulation Mode.\n");
        return INVALID_HANDLE_VALUE;
    } 

    HANDLE h = openPortWin(port_name);
    if (h == INVALID_HANDLE_VALUE) {
        printf("Failed to open port %s. Falling back to simulation mode.\n", port_name);
    } else {
        initSioWin(h);
        printf("Successfully opened %s.\n", port_name);
    }
    return h;
}

void wait_for_handshake(HANDLE h_serial) {
    printf("Waiting for robot handshake...\n");
    while (1) {
        char response = get_robot_response(h_serial);

        if (response == 'h' || response == 'H') { 
            printf("Received handshake.\n");
            break;
        }
    }
}

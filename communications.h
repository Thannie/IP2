#ifndef COMMUNICATIONS_H
#define COMMUNICATIONS_H
#include "win_serial_comm.h"

char get_robot_response(HANDLE hSerial);
void unget_robot_response(char c);
void send_to_robot(HANDLE hSerial, char cmd);
void send_command_sequence(HANDLE h_serial, char cmd);
HANDLE setup_serial_connection(const char *port_name);
void wait_for_handshake(HANDLE h_serial);

#endif
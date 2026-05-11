#include <stdio.h>
#include <stdlib.h>
#include "leelib.h"

void read_edge(int *i, int *j) {
   int cx, cy;
   char d;
   scanf("%d %d %c", &cy, &cx, &d);
   if (d == 's') { 
      *i = 2 + cy * 2 + 1; 
      *j = 2 + cx * 2; 
   } else if (d == 'e') { 
      *i = 2 + cy * 2; 
      *j = 2 + cx * 2 + 1; 
   } else { 
      fprintf(stderr, "error on direction: %c\n", d); 
      exit(1); 
   }  
}

void read_station(int *i, int *j) {
   int s;
   scanf("%d", &s);
   switch (s) {
      case 1: *i = 12, *j = 4; break;
      case 2: *i = 12, *j = 6; break;
      case 3: *i = 12, *j = 8; break;
      case 4: *i = 8, *j = 12; break;
      case 5: *i = 6, *j = 12; break;
      case 6: *i = 4, *j = 12; break;
      case 7: *i = 0, *j = 8; break;
      case 8: *i = 0, *j = 6; break;
      case 9: *i = 0, *j = 4; break;
      case 10: *i = 4, *j = 0; break;
      case 11: *i = 6, *j = 0; break;
      case 12: *i = 8, *j = 0; break;
      default: fprintf(stderr, "Illegal station\n"); exit(-1);
   }
}

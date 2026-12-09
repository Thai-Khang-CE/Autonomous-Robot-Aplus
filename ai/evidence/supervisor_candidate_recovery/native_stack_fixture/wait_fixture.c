#include <unistd.h>
void fixture_wait(void){sleep(3);}
int main(void){fixture_wait();return 0;}

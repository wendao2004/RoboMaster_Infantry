#ifndef __KEY_H
#define __KEY_H	 
#include "sys.h" 

#define KEY 			PAin(0)   //PA0

extern u16 KEY_Flag; 


void KEY_Init(void);	//IO≥ı ºªØ
void KEY_Scan(void);			    
#endif

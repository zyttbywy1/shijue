#ifndef UART_H
#define UART_H

#define BUF_SIZE 32

extern volatile unsigned char sokoban_uart_phase;
extern volatile unsigned char sokoban_map_received;
extern volatile unsigned char sokoban_map_dirty;
extern volatile unsigned char sokoban_map_complete;
extern volatile unsigned char sokoban_track_dirty;
extern volatile unsigned char sokoban_track_received;
extern volatile unsigned char sokoban_map_target_count;
extern volatile unsigned char sokoban_map_wall_count;
extern volatile unsigned char sokoban_map_box_count;
extern volatile unsigned char sokoban_map_tnt_count;
void uart3_rx_interrupt_new_handler(void);
void uart3_rx_art(unsigned char data);
void SokobanUart_RequestMap(void);
signed char SokobanUart_BuildLevelFromMap(unsigned char *level,
                                          unsigned char player_x,
                                          unsigned char player_y,
                                          unsigned char *out_box_cnt,
                                          unsigned char *out_target_cnt,
                                          unsigned char *out_wall_cnt,
                                          unsigned char *out_player_row,
                                          unsigned char *out_player_col);
void SokobanUart_DrawMapOnIps200(unsigned short x0, unsigned short y0);
void SokobanUart_DrawTrackingOnIps200(unsigned short x0, unsigned short y0);
signed char SokobanUart_GetPlayerFieldCm(float *out_x_cm, float *out_y_cm);
unsigned int SokobanUart_GetLastTrackRxTick10ms(void);
signed char SokobanUart_SelectBestStartPoint(unsigned char prefer_x,
                                             unsigned char prefer_y,
                                             unsigned char *out_x,
                                             unsigned char *out_y);
signed char SokobanUart_AdapterTick(unsigned char *next_dir);
signed char SokobanUart_GetLastAdapterStatus(void);
// void process_uart1_rx_data(void);
void SendDataToHost();
#endif

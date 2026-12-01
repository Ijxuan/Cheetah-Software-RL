#ifndef PROJECT_RT_ETHERCAT_H
#define PROJECT_RT_ETHERCAT_H

#include <cstddef>
#include <cstdint>

class MotorFeedback;

void rt_ethercat_init();
void rt_ethercat_run(MotorFeedback* feedback = nullptr);
void rt_ethercat_init(const char* ifname);

struct TiBoardData;
struct TiBoardCommand;

void rt_ethercat_get_data(TiBoardData* data, MotorFeedback* feedback = nullptr);
// Decode one gateway input process image. Both data arrays have four elements.
void rt_ethercat_decode_input(const uint8_t* input, std::size_t input_size,
                             TiBoardData* cache, TiBoardData* data,
                             MotorFeedback* feedback);
void rt_ethercat_set_command(TiBoardCommand* command);


#endif //PROJECT_RT_ETHERCAT_H

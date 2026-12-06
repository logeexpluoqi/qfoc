/*
 * @Author: luoqi 
 * @Date: 2022-03-16 09:26:15 
 * @Last Modified by: luoqi
 * @Last Modified time: 2022-11-29 09:53:46
 */

#ifndef _HPF_H_
#define _HPF_H_

#ifdef __cplusplus
 extern "C" {
#endif

typedef float fp_t;

typedef struct _hpf_first_order
{
    fp_t fc;       // cut-off frequency
    fp_t y_k1;     // last output
    fp_t alpha;    // filter coefficient
    fp_t ts;       // samping period
    fp_t u_k1;     // last input
}HpfIIR1;

int hpf_iir1_init(HpfIIR1 *filter, fp_t fc, fp_t fs);

fp_t hpf_iir1_calcu(HpfIIR1 *filter, fp_t u_k);

int hpf_iir1_fc_set(HpfIIR1 *filter, fp_t fc);

int hpf_iir1_reset(HpfIIR1 *filter);

#ifdef __cplusplus
 }
#endif

#endif
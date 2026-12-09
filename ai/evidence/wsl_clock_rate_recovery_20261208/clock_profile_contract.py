import math
RATE_SCREEN_PPM=1000.0
def estimated_rate_ppm(sample):
 for key in ['tick_us','freq_scaled_ppm','hz']:
  if type(sample.get(key)) is not int:raise ValueError('integer clock adjustment fields required')
 if sample['hz']!=100 or not 0<sample['tick_us']<20000:raise ValueError('unsupported clock adjustment profile')
 return (sample['tick_us']/10000.0-1.0)*1e6+sample['freq_scaled_ppm']/65536.0

def rate_profile_is_valid(sample):
 try:return math.isfinite(estimated_rate_ppm(sample)) and abs(estimated_rate_ppm(sample))<=RATE_SCREEN_PPM
 except (ValueError,TypeError,KeyError):return False

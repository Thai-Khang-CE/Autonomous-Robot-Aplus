import json
from clock_profile_contract import rate_profile_is_valid,estimated_rate_ppm
cases=[]
for tick,freq,expected in [(10000,0,True),(10001,-2755910,True),(10004,0,True),(9167,0,False),(11000,0,False),(10010,6553600,False),(9990,-6553600,False)]:
 sample={'tick_us':tick,'freq_scaled_ppm':freq,'hz':100};actual=rate_profile_is_valid(sample);assert actual==expected
 cases.append({'sample':sample,'estimated_ppm':estimated_rate_ppm(sample),'accepted':actual})
for bad in [{},{'tick_us':True,'freq_scaled_ppm':0,'hz':100},{'tick_us':10000,'freq_scaled_ppm':0,'hz':1000}]:assert not rate_profile_is_valid(bad)
print(json.dumps({'result':'PASS','cases':cases,'malformed_rejected':3},indent=2))

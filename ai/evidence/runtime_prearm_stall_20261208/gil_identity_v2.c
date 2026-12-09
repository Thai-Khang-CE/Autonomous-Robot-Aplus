#define Py_BUILD_CORE
#include <Python.h>
#include "internal/pycore_interp.h"
#include <stdint.h>
#include <stddef.h>
uintptr_t aplus_gil_field(int field) {
 struct _gil_runtime_state *gil=PyInterpreterState_Main()->ceval.gil;
 switch(field) {
 case 0:return (uintptr_t)gil;
 case 1:return (uintptr_t)&gil->cond;
 case 2:return (uintptr_t)&gil->mutex;
 case 3:return (uintptr_t)&gil->switch_cond;
 case 4:return (uintptr_t)&gil->switch_mutex;
 case 5:return (uintptr_t)&gil->last_holder;
 case 6:return (uintptr_t)&gil->locked;
 case 7:return (uintptr_t)&gil->switch_number;
 case 8:return offsetof(PyThreadState,native_thread_id);
 case 9:return sizeof(((PyThreadState*)0)->native_thread_id);
 default:return 0;
 }
}

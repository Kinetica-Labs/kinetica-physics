#pragma once
// KP_FORCE_INLINE — функция обязана встроиться в место вызова. Ставится на шаги горячего цикла, которые вынесены
// из него ради чтения: их зовут на каждую площадку или тело, и вызов стоил бы дороже самой работы. Сам компилятор
// встраивает не все из них, а методы класса — почти никогда.

#if defined(__GNUC__) || defined(__clang__)
#define KP_FORCE_INLINE __attribute__((always_inline)) inline
#elif defined(_MSC_VER)
#define KP_FORCE_INLINE __forceinline
#else
#define KP_FORCE_INLINE inline
#endif

#ifndef FFT_H
#define FFT_H

#include <complex>

// 제자리(in-place) radix-2 FFT.
// n은 2의 거듭제곱이어야 한다. 아니면 아무것도 바꾸지 않고 false를 돌려준다.
// 결과는 1/sqrt(n)로 나누므로 fft 다음에 ifft를 하면 원래 값으로 돌아온다.
bool fft(std::complex<float>* data, int n);
bool ifft(std::complex<float>* data, int n);

#endif

#include "fft.h"

#include <algorithm>
#include <cmath>

namespace {

const double PI = 3.14159265358979323846;

bool isPowerOfTwo(int n)
{
    return n > 0 && (n & (n - 1)) == 0;
}

// 인덱스의 비트를 뒤집은 자리로 값을 옮긴다. j는 뒤집힌 채로 1씩 커지는 카운터다.
void reorder(std::complex<float>* data, int n)
{
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n / 2;
        while (j & bit) {
            j ^= bit;
            bit /= 2;
        }
        j ^= bit;
        if (i < j) std::swap(data[i], data[j]);
    }
}

bool transform(std::complex<float>* data, int n, double direction)
{
    if (!isPowerOfTwo(n)) return false;

    reorder(data, n);

    // 길이 2짜리 묶음부터 시작해 두 배씩 합쳐 간다.
    for (int size = 2; size <= n; size *= 2) {
        const int half = size / 2;
        for (int k = 0; k < half; k++) {
            const double angle = direction * 2.0 * PI * k / size;
            const std::complex<float> twiddle((float)std::cos(angle), (float)std::sin(angle));
            for (int start = k; start < n; start += size) {
                const std::complex<float> even = data[start];
                const std::complex<float> odd = twiddle * data[start + half];
                data[start] = even + odd;
                data[start + half] = even - odd;
            }
        }
    }

    const float scale = 1.0f / std::sqrt((float)n);
    for (int i = 0; i < n; i++) data[i] *= scale;
    return true;
}

} // namespace

bool fft(std::complex<float>* data, int n) { return transform(data, n, -1.0); }
bool ifft(std::complex<float>* data, int n) { return transform(data, n, 1.0); }

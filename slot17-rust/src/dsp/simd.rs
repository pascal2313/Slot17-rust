//! Dot products written so LLVM really can vectorize them.
//!
//! A plain `acc += x * h` loop over `f32` is a strictly ordered reduction: without fast-math the
//! compiler may not reorder it, so it stays scalar. Keeping `LANES` independent accumulators makes
//! the reordering explicit, which maps directly onto NEON (`aarch64`) or SSE/AVX registers.

use num_complex::Complex32;

/// `sum(x[i] * h[i])` for complex samples and real taps. Uses the shorter of both lengths.
#[inline]
pub fn dot_real<const LANES: usize>(x: &[Complex32], h: &[f32]) -> Complex32 {
    let n = x.len().min(h.len());
    let (x, h) = (&x[..n], &h[..n]);
    let mut re = [0.0f32; LANES];
    let mut im = [0.0f32; LANES];

    let xc = x.chunks_exact(LANES);
    let hc = h.chunks_exact(LANES);
    let (xr, hr) = (xc.remainder(), hc.remainder());
    for (xs, hs) in xc.zip(hc) {
        for k in 0..LANES {
            re[k] += xs[k].re * hs[k];
            im[k] += xs[k].im * hs[k];
        }
    }

    let mut acc = Complex32::new(re.iter().sum(), im.iter().sum());
    for (&xv, &hv) in xr.iter().zip(hr) {
        acc.re += xv.re * hv;
        acc.im += xv.im * hv;
    }
    acc
}

/// `sum(x[i] * h[n - 1 - i])`: real taps traversed backwards (true convolution order).
#[inline]
pub fn dot_real_reversed<const LANES: usize>(x: &[Complex32], h: &[f32]) -> Complex32 {
    let n = x.len().min(h.len());
    let (x, h) = (&x[..n], &h[..n]);
    let mut re = [0.0f32; LANES];
    let mut im = [0.0f32; LANES];

    let xc = x.chunks_exact(LANES);
    let hc = h.rchunks_exact(LANES);
    let (xr, hr) = (xc.remainder(), hc.remainder());
    for (xs, hs) in xc.zip(hc) {
        for k in 0..LANES {
            re[k] += xs[k].re * hs[LANES - 1 - k];
            im[k] += xs[k].im * hs[LANES - 1 - k];
        }
    }

    let mut acc = Complex32::new(re.iter().sum(), im.iter().sum());
    for (&xv, &hv) in xr.iter().zip(hr.iter().rev()) {
        acc.re += xv.re * hv;
        acc.im += xv.im * hv;
    }
    acc
}

/// `sum(x[i] * t[i])` for two complex slices (no conjugation).
#[inline]
pub fn dot_complex<const LANES: usize>(x: &[Complex32], t: &[Complex32]) -> Complex32 {
    let n = x.len().min(t.len());
    let (x, t) = (&x[..n], &t[..n]);
    let mut re = [0.0f32; LANES];
    let mut im = [0.0f32; LANES];

    let xc = x.chunks_exact(LANES);
    let tc = t.chunks_exact(LANES);
    let (xr, tr) = (xc.remainder(), tc.remainder());
    for (xs, ts) in xc.zip(tc) {
        for k in 0..LANES {
            re[k] += xs[k].re * ts[k].re - xs[k].im * ts[k].im;
            im[k] += xs[k].re * ts[k].im + xs[k].im * ts[k].re;
        }
    }

    let mut acc = Complex32::new(re.iter().sum(), im.iter().sum());
    for (&xv, &tv) in xr.iter().zip(tr) {
        acc.re += xv.re * tv.re - xv.im * tv.im;
        acc.im += xv.re * tv.im + xv.im * tv.re;
    }
    acc
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Complex32, b: Complex32) -> bool {
        (a - b).norm() <= 1e-4 * (1.0 + b.norm())
    }

    #[test]
    fn lane_dot_products_equal_the_plain_sums_for_every_length() {
        let x: Vec<Complex32> = (0..70)
            .map(|i| Complex32::new((i as f32 * 0.7).sin(), (i as f32 * 1.3).cos()))
            .collect();
        let t: Vec<Complex32> = (0..70)
            .map(|i| Complex32::new((i as f32 * 0.2).cos(), (i as f32 * 0.9).sin()))
            .collect();
        // Deliberately asymmetric, so a wrong direction is noticed.
        let h: Vec<f32> = (0..70).map(|i| (i as f32 * 0.37).sin() + i as f32 * 0.01).collect();

        for n in 0..=70 {
            let real: Complex32 = (0..n).map(|i| x[i] * h[i]).sum();
            let reversed: Complex32 = (0..n).map(|i| x[i] * h[n - 1 - i]).sum();
            let complex: Complex32 = (0..n).map(|i| x[i] * t[i]).sum();
            assert!(close(dot_real::<8>(&x[..n], &h[..n]), real), "real n={n}");
            assert!(
                close(dot_real_reversed::<8>(&x[..n], &h[..n]), reversed),
                "reversed n={n}"
            );
            assert!(close(dot_complex::<8>(&x[..n], &t[..n]), complex), "complex8 n={n}");
            assert!(close(dot_complex::<4>(&x[..n], &t[..n]), complex), "complex4 n={n}");
        }
    }
}

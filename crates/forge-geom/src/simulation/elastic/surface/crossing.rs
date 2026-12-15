//! Monotone root isolation for four linearly moving points. The scalar
//! triple product vanishes at coplanarity. Stationary points split a cubic
//! into at most three monotone intervals, including the double-crossing case
//! where the endpoint signs agree. No allocation or time sampling grid.
use glam::DVec3;

fn coefficients([r, a, b]: [DVec3; 3], [end, e, f]: [DVec3; 3]) -> [f64; 4] {
    let (dr, da, db) = (end - r, e - a, f - b);
    let n = a.cross(b);
    let dn = da.cross(b) + a.cross(db);
    let ddn = da.cross(db);
    [
        r.dot(n),
        dr.dot(n) + r.dot(dn),
        dr.dot(dn) + r.dot(ddn),
        dr.dot(ddn),
    ]
}

fn splits([_, c, q, k]: [f64; 4]) -> [f64; 3] {
    let mut bounds = [1.; 3];
    let (a, b) = (3. * k, 2. * q);
    if a == 0. {
        if b != 0. {
            bounds[0] = -c / b;
        }
    } else {
        let det = b * b - 4. * a * c;
        if det > 0. {
            // Avoid cancellation between nearly equal b and sqrt(det).
            let t = -0.5 * (b + det.sqrt().copysign(b));
            bounds[0] = t / a;
            bounds[1] = c / t;
        }
    }
    for t in &mut bounds[..2] {
        if !(*t > 0. && *t < 1.) {
            *t = 1.;
        }
    }
    if bounds[0] > bounds[1] {
        bounds.swap(0, 1);
    }
    bounds
}

/// First interior hit that also satisfies the caller's finite-feature test.
/// An infinite-line or plane hit may lie outside the segments or triangle.
pub(super) fn first<T>(
    start: [DVec3; 3],
    end: [DVec3; 3],
    mut check: impl FnMut(f64) -> Option<T>,
) -> Option<T> {
    let coeff = coefficients(start, end);
    let [p, q, r, s] = coeff;
    if q == 0. && r == 0. && s == 0. {
        return None;
    }
    if r == 0. && s == 0. {
        let t = -p / q;
        return if t > 0. && t <= 1. { check(t) } else { None };
    }
    let value = |t: f64| p + t * (q + t * (r + t * s));
    let mut prev = 0.;
    let mut v = p;
    for next in splits(coeff) {
        if next <= prev {
            continue;
        }
        let w = value(next);
        if w == 0. {
            if let Some(hit) = check(next) {
                return Some(hit);
            }
        } else if v != 0. && v.is_sign_negative() != w.is_sign_negative() {
            let (mut lo, mut hi) = (prev, next);
            for _ in 0..44 {
                let mid = 0.5 * (lo + hi);
                let x = value(mid);
                if x == 0. {
                    lo = mid;
                    hi = mid;
                    break;
                }
                if x.is_sign_negative() == v.is_sign_negative() {
                    lo = mid
                } else {
                    hi = mid
                }
            }
            if let Some(hit) = check(0.5 * (lo + hi)) {
                return Some(hit);
            }
        }
        if next == 1. {
            break;
        }
        prev = next;
        v = w;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cubic_visits_all_three_crossings_in_time_order_without_a_sampling_grid() {
        let v = |t: f64| {
            [
                DVec3::X * (t - 0.125),
                DVec3::Y * (t - 0.501),
                DVec3::Z * (t - 0.50101),
            ]
        };
        let mut times = vec![];
        let result = first(v(0.), v(1.), |t| {
            times.push(t);
            (times.len() == 3).then_some(t)
        });
        assert_eq!(times.len(), 3);
        assert_eq!(result, times.last().copied());
        for (t, expect) in times.into_iter().zip([0.125, 0.501, 0.50101]) {
            assert!((t - expect).abs() < 1e-9);
        }
    }
}

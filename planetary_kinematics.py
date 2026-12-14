"""Fixed-ring planetary stage: sun input, carrier output (absolute angles, rad)."""
def stage(th_sun, Ns, Nr):
    Np = (Nr - Ns) // 2
    th_c = th_sun / (1 + Nr / Ns)
    th_p = th_c - Ns / Np * (th_sun - th_c)   # planet spin
    return th_c, th_p

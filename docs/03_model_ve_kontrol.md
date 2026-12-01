# 03 – Model ve kontrol

Referans uygulama: `reference/denge_robotu_sim/` (MATLAB/Simulink). Firmware'deki denetleyici `controller_step.m` ile aynı mantıkta olmalı. Kazançların kaynağı: `docs/kazanc_jgb37_65mm_3S.json`.

## Koordinatlar ve durumlar
- x: teker merkezinin kat ettiği yol [m], ẋ: hız
- θ: gövde eğimi, **öne eğilme pozitif** [rad], θ̇
- ψ: sapma (yaw) açısı [rad], ψ̇
- α: tekerin gövdeye göre açısı. **Enkoder α'yı ölçer**, x'i değil: x = r·(α + θ)

## Doğrusal olmayan model (Lagrange)
```
M11 = mb + 2mw + 2(Iw + Jr)/r²
M12 = mb·l·cosθ − 2Jr/r
M22 = Ib + mb·l² + 2Jr
[M11 M12; M12 M22]·[ẍ; θ̈] = [τ/r + mb·l·sinθ·θ̇²;  −τ + mb·g·l·sinθ]
τ = τL + τR,  τi = Kt·ii − τf·sign(α̇i),  ii = (ui − Ke·α̇i)/R
Jψ·ψ̈ = (d/2r)·(τR − τL)
```
Motor modeli: endüktans ihmal (elektriksel zaman sabiti ≈ 1 ms ≪ 5 ms).

## Parametreler (JGB37-520, Ø65, 3S; tahmin)
| | Değer |
|---|---|
| Gövde kütlesi mb (motorlar dahil, tekerler hariç) | 0,915 kg |
| AM yüksekliği l | 44,8 mm |
| Gövde ataleti Ib (AM etrafında) | 2,57×10⁻³ kg·m² |
| Teker r / iz d | 32,5 mm / 200 mm |
| Yansıyan rotor ataleti Jr | 2×10⁻⁴ kg·m² |
| Sapma ataleti Jψ | 8,6×10⁻³ kg·m² |
| R / Ke / Kt / τf | 3,43 Ω / 0,114 V·s/rad / 0,056 N·m/A / 0,009 N·m |
| Pil (yükte) / sürücü düşümü | 10,8 V / 0,3 V |

Açık çevrim kutuplar: 0; −11,4; −2,4; **+8,9 rad/s** (kararsız; eğim ~0,08 s'de ikiye katlanır).

## Denge: ayrık LQR (Ts = 5 ms, 200 Hz)
Bryson ağırlıkları: x 0,10 m; ẋ 0,25 m/s; θ 4°; θ̇ 60°/s; u 10,5 V.
```
u0 = −K·[x − x_ref,  ẋ − v_cmd,  θ − θ_ff,  θ̇] + u_ff      (u0 = iki motora ortak gerilim, V)
K  = [−73.4, −72.0, −148.4, −13.94]   (V/m, V/(m/s), V/rad, V/(rad/s))
     = eğim 2,59 V/°, eğim hızı 0,243 V/(°/s)
```
Kapalı çevrim kutuplar: −130; −14,7; −1,57 ± 1,10j rad/s.
İşaret kontrolü: robot öne eğilince (θ > 0) u0 > 0 olmalı ve tekerler öne dönmeli. Değilse motor yönü veya θ işareti ters.
Konum ve eğim kazançlarının aynı işaretli olması doğru (sistem minimum fazlı değil).

## İleri besleme
Hız komutu rampası (|a| ≤ 0,4 m/s², |v| ≤ 0,3 m/s) ve süzülmüş ivme a_f (τ = 0,15 s):
```
θ_ff = 0.185·a_f          [rad]
u_ff = 3.505·v_cmd + 1.399·a_f    [V]   (3.505 = Ke/r, zemk telafisi)
```
Etkisi: 1 m'de aşma ~12 cm → ~3 cm.

## Sapma (yaw): PID, uL = u0 − Δ, uR = u0 + Δ
```
ψ_cmd += ω_cmd·Ts ;  ψ_cmd, ψ̂'ten en fazla ±0,5 rad uzaklaşabilir (sarım önleme)
Δ = Kp·(ψ_cmd − ψ̂) + Kd·(ω_cmd − gz) + Ki·∫(ψ_cmd − ψ̂),  ∫ sınırı ±0,2 rad·s
Kp = 19.2 V/rad,  Kd = 2.21 V/(rad/s),  Ki = 38.4 V/(rad·s)   (ωn = 15 rad/s, ζ = 1)
```
90° dönüş referansı: kübik profil, ~1,5 s.

## Rota takibi (Kanayama) – yanaşma ve rota için
Hata robot ekseninde: ex (ileri), ey (yanal), eψ.
```
v_cmd = vr·cos(eψ) + kx·ex
ω_cmd = ωr + vr·(ky·ey + kψ·sin eψ)
kx = 1.5, ky = 10, kψ = 3;  |v_cmd| ≤ 0.3,  |ω_cmd| ≤ 2.0
```

## Kestirim
- Eğim: tamamlayıcı filtre θ̂ = 0,99·(θ̂ + ωy·Ts) + 0,01·atan2(ax, az). Gyro ofseti açılışta 2 s; "dik" açı dengede kalibre edilir. 1° montaj hatası ≈ 3,5 cm konum ötelenmesi.
- Hız: v̂ = r·(Δα/Ts + θ̇), 2 örnek ortalama.
- Sapma: ψ̂ = 0,98·(ψ̂ + gz·Ts) + 0,02·ψ_enc, ψ_enc = r·(αR − αL)/d.
- Odometri: X̂ += v̂·cosψ̂·Ts, Ŷ += v̂·sinψ̂·Ts.

## Motor komutu
1. uL, uR'ye ölü bölge telafisi: |u| > 0,02 V ise u += sign(u)·V_db (V_db ölçülecek; tahmin 0,55 V).
2. Doyma: |u| ≤ V_pil − 0,3.
3. PWM görev oranı = |u| / V_pil (ölçülen), DIR = sign(u). PWM 20 kHz.
4. |θ̂| > 45° → motorlar kapalı (DUSTU).

## Simülasyon sonuçları (bu donanım, tahmini parametrelerle)
- ±10° toparlanma: 0,68 s; toparlanabilir en büyük eğim ≥ 40°; anlık akım 3,1 A
- 1 m hareket: son konum 0,99 m, en büyük eğim 4,8°, gerilimin %34'ü kullanılıyor
- Gecikme < 10 ms olmalı; 20 ms'de salınım başlıyor (önceki analiz)

**Motor parametreleri ölçülünce K, FF ve sapma kazançları yeniden hesaplanmalı** (MATLAB: `design_controller(robot_params())`).

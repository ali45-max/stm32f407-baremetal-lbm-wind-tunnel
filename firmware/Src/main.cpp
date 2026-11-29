#include <cstdint>
#include <cmath>
#include <cstring>
#include "usb_cdc.hpp"

#define REG32(addr) (*(volatile uint32_t*)(addr))

#define FLASH_ACR       REG32(0x40023C00UL)
#define PWR_CR          REG32(0x40007000UL)
#define RCC_CR          REG32(0x40023800UL)
#define RCC_PLLCFGR     REG32(0x40023804UL)
#define RCC_CFGR        REG32(0x40023808UL)
#define RCC_AHB1ENR     REG32(0x40023830UL)
#define RCC_APB2ENR     REG32(0x40023844UL)

#define GPIOA_MODER     REG32(0x40020000UL)
#define GPIOA_AFRL      REG32(0x40020020UL)
#define GPIOD_MODER     REG32(0x40020C00UL)
#define GPIOD_ODR       REG32(0x40020C14UL)
#define GPIOE_MODER     REG32(0x40021000UL)
#define GPIOE_BSRR      REG32(0x40021018UL)

#define SPI1_CR1        REG32(0x40013000UL)
#define SPI1_SR         REG32(0x40013008UL)
#define SPI1_DR         REG32(0x4001300CUL)

#define SCB_CPACR       REG32(0xE000ED88UL)

constexpr int NX = 64;
constexpr int NY = 28;
constexpr float U_IN = 0.135f;
constexpr float OMEGA = 1.87f;
constexpr float CHORD = 22.0f; // NACA 0012 veter uzunluğu (hücre)

float f[NY][NX][9];
float row_buf[3][NX][9];

float dye[NY][NX];
float dye_next[NY][NX];

uint8_t obstacle[NY][NX];
uint8_t frame_buffer[NY * NX];

float obs_x = 22.0f, obs_y = 14.0f;
float obs_vx = 0.0f, obs_vy = 0.0f;
float current_aoa_deg = 6.0f;
float last_rendered_aoa = -999.0f;
float last_rendered_x = -999.0f;
float last_rendered_y = -999.0f;

float cl_filtered = 0.0f;
float cd_filtered = 0.0f;

// MEMS İvmeölçer durumu (0 = yok, 1 = LIS3DSH, 2 = LIS302DL)
uint8_t mems_type = 0;
float mems_zero_pitch = 0.0f;

constexpr float w[9] = {
    4.0f / 9.0f,
    1.0f / 9.0f, 1.0f / 9.0f, 1.0f / 9.0f, 1.0f / 9.0f,
    1.0f / 36.0f, 1.0f / 36.0f, 1.0f / 36.0f, 1.0f / 36.0f
};
constexpr int cx[9]     = { 0,  1,  0, -1,  0,  1, -1, -1,  1 };
constexpr int cy[9]     = { 0,  0,  1,  0, -1,  1,  1, -1, -1 };
constexpr int opp[9]    = { 0,  3,  4,  1,  2,  7,  8,  5,  6 };
constexpr int slip_y[9] = { 0,  1,  4,  3,  2,  8,  7,  6,  5 };

// --- Bare-Metal SPI1 & MEMS İvmeölçer Sürücüsü ---
inline uint8_t spi1_xfer(uint8_t data) {
    while (!(SPI1_SR & (1U << 1))); // TXE
    SPI1_DR = data;
    while (!(SPI1_SR & (1U << 0))); // RXNE
    return static_cast<uint8_t>(SPI1_DR);
}

uint8_t mems_read_reg(uint8_t reg) {
    GPIOE_BSRR = (1U << (3 + 16)); // PE3 Low (CS aktif)
    spi1_xfer(reg | 0x80U);
    uint8_t val = spi1_xfer(0x00U);
    GPIOE_BSRR = (1U << 3);        // PE3 High (CS pasif)
    return val;
}

void mems_write_reg(uint8_t reg, uint8_t val) {
    GPIOE_BSRR = (1U << (3 + 16));
    spi1_xfer(reg & 0x7FU);
    spi1_xfer(val);
    GPIOE_BSRR = (1U << 3);
}

void mems_init() {
    RCC_AHB1ENR |= (1U << 0) | (1U << 4);
    RCC_APB2ENR |= (1U << 12);

    GPIOE_MODER &= ~(3U << 6);
    GPIOE_MODER |=  (1U << 6);
    GPIOE_BSRR   =  (1U << 3);

    GPIOA_MODER &= ~((3U << 10) | (3U << 12) | (3U << 14));
    GPIOA_MODER |=  ((2U << 10) | (2U << 12) | (2U << 14));
    GPIOA_AFRL  &= ~((0xFU << 20) | (0xFU << 24) | (0xFU << 28));
    GPIOA_AFRL  |=  ((5U << 20) | (5U << 24) | (5U << 28));

    // SPI1 Mode 3 (CPOL=1, CPHA=1), Baud = fPCLK/64 (~1.3 MHz - daha güvenli)
    SPI1_CR1 = (1U << 2) | (1U << 1) | (1U << 0) | (1U << 9) | (1U << 8) | (5U << 3) | (1U << 6);
    for (volatile int i = 0; i < 50000; ++i);

    uint8_t who = mems_read_reg(0x0F);
    if (who == 0x3B) {
        mems_type = 2; // LIS302DL
        mems_write_reg(0x20, 0x47);
    } else if (who != 0x00 && who != 0xFF) {
        // LIS3DSH (0x3F) veya uyumlu SPI MEMS çipi
        mems_type = 1;
        mems_write_reg(0x20, 0x67); // CTRL_REG4: 100 Hz, X/Y/Z aktif
        mems_write_reg(0x24, 0x00); // CTRL_REG5: +/- 2g
    }

    if (mems_type != 0) {
        for (volatile int i = 0; i < 200000; ++i);
        if (mems_type == 1) {
            int16_t x_raw = static_cast<int16_t>((mems_read_reg(0x29) << 8) | mems_read_reg(0x28));
            int16_t y_raw = static_cast<int16_t>((mems_read_reg(0x2B) << 8) | mems_read_reg(0x2A));
            int16_t z_raw = static_cast<int16_t>((mems_read_reg(0x2D) << 8) | mems_read_reg(0x2C));
            mems_zero_pitch = atan2f(static_cast<float>(x_raw + y_raw), static_cast<float>(z_raw)) * 57.2958f;
        } else {
            int8_t x_raw = static_cast<int8_t>(mems_read_reg(0x29));
            int8_t y_raw = static_cast<int8_t>(mems_read_reg(0x2B));
            int8_t z_raw = static_cast<int8_t>(mems_read_reg(0x2D));
            mems_zero_pitch = atan2f(static_cast<float>(x_raw + y_raw), static_cast<float>(z_raw)) * 57.2958f;
        }
    }
}

float mems_read_pitch_deg() {
    if (mems_type == 1) {
        int16_t x_raw = static_cast<int16_t>((mems_read_reg(0x29) << 8) | mems_read_reg(0x28));
        int16_t y_raw = static_cast<int16_t>((mems_read_reg(0x2B) << 8) | mems_read_reg(0x2A));
        int16_t z_raw = static_cast<int16_t>((mems_read_reg(0x2D) << 8) | mems_read_reg(0x2C));
        return atan2f(static_cast<float>(x_raw + y_raw), static_cast<float>(z_raw)) * 57.2958f - mems_zero_pitch;
    } else if (mems_type == 2) {
        int8_t x_raw = static_cast<int8_t>(mems_read_reg(0x29));
        int8_t y_raw = static_cast<int8_t>(mems_read_reg(0x2B));
        int8_t z_raw = static_cast<int8_t>(mems_read_reg(0x2D));
        return atan2f(static_cast<float>(x_raw + y_raw), static_cast<float>(z_raw)) * 57.2958f - mems_zero_pitch;
    }
    return 0.0f;
}

void system_init() {
    SCB_CPACR |= (0xFU << 20);
    __asm volatile ("dsb");
    __asm volatile ("isb");

    RCC_CR |= (1U << 16);
    while (!(RCC_CR & (1U << 17)));

    REG32(0x40023840UL) |= (1U << 28);
    PWR_CR |= (3U << 14);
    FLASH_ACR = (5U << 0) | (1U << 8) | (1U << 9) | (1U << 10);

    RCC_PLLCFGR = (8U << 0) | (336U << 6) | (0U << 16) | (1U << 22) | (7U << 24);
    RCC_CR |= (1U << 24);
    while (!(RCC_CR & (1U << 25)));

    RCC_CFGR = (0U << 4) | (5U << 10) | (4U << 13);
    RCC_CFGR |= (2U << 0);
    while (((RCC_CFGR >> 2) & 3U) != 2U);

    RCC_AHB1ENR |= (1U << 3);
    GPIOD_MODER &= ~(3U << 24);
    GPIOD_MODER |=  (1U << 24);
}

// NACA 0012 Kanat Profili Nokta Testi (Quarter-Chord merkezli)
inline bool point_in_naca0012(float gx, float gy, float cx_pos, float cy_pos, float cos_a, float sin_a) {
    float dx = gx - cx_pos;
    float dy = gy - cy_pos;

    // Hücum açısına göre ters döndürme (hücum kenarı sola bakar, pozitif AoA burun yukarı kaldırır)
    float lx =  dx * cos_a - dy * sin_a + 0.25f * CHORD;
    float ly =  dx * sin_a + dy * cos_a;

    if (lx < 0.0f || lx > CHORD) return false;
    float xc = lx / CHORD;

    // NACA 0012 kalınlık dağılımı (t = 0.14 görsel netlik için hafif güçlendirilmiş)
    constexpr float t = 0.14f;
    float yt = 5.0f * t * CHORD * (0.2969f * sqrtf(xc) - 0.1260f * xc
             - 0.3516f * xc * xc + 0.2843f * xc * xc * xc - 0.1015f * xc * xc * xc * xc);

    return fabsf(ly) <= (yt + 0.35f);
}

void update_airfoil() {
    float tx = static_cast<float>(usb_cdc::target_obs_x);
    float ty = static_cast<float>(usb_cdc::target_obs_y);

    if (tx < 12.0f) tx = 12.0f;
    if (tx > NX - 18.0f) tx = NX - 18.0f;
    if (ty < 6.0f) ty = 6.0f;
    if (ty > NY - 6.0f) ty = NY - 6.0f;

    float dx = (tx - obs_x) * 0.55f;
    float dy = (ty - obs_y) * 0.55f;
    if (dx >  1.5f) dx =  1.5f;
    if (dx < -1.5f) dx = -1.5f;
    if (dy >  1.5f) dy =  1.5f;
    if (dy < -1.5f) dy = -1.5f;

    obs_vx = (dx > 0.08f) ? 0.08f : ((dx < -0.08f) ? -0.08f : dx);
    obs_vy = (dy > 0.08f) ? 0.08f : ((dy < -0.08f) ? -0.08f : dy);
    obs_x += dx;
    obs_y += dy;

    // Hücum açısı = MEMS ivmeölçer eğimi + fare tekerleği ofseti
    float pitch_mems = mems_read_pitch_deg();
    float target_aoa = pitch_mems + static_cast<float>(usb_cdc::wheel_aoa_offset);
    if (target_aoa >  26.0f) target_aoa =  26.0f;
    if (target_aoa < -18.0f) target_aoa = -18.0f;
    current_aoa_deg += (target_aoa - current_aoa_deg) * 0.35f;

    // Yalnızca konum veya açı değiştiyse kanat maskesini yeniden hesapla
    if (fabsf(obs_x - last_rendered_x) < 0.05f &&
        fabsf(obs_y - last_rendered_y) < 0.05f &&
        fabsf(current_aoa_deg - last_rendered_aoa) < 0.15f) {
        return;
    }

    last_rendered_x = obs_x;
    last_rendered_y = obs_y;
    last_rendered_aoa = current_aoa_deg;

    float rad = current_aoa_deg * 0.01745329f;
    float cos_a = cosf(rad);
    float sin_a = sinf(rad);

    for (int y = 0; y < NY; ++y) {
        for (int x = 0; x < NX; ++x) {
            uint8_t is_obs = point_in_naca0012(static_cast<float>(x), static_cast<float>(y),
                                               obs_x, obs_y, cos_a, sin_a) ? 1 : 0;

            if (obstacle[y][x] == 1 && is_obs == 0) {
                float ux0 = U_IN + obs_vx * 0.5f;
                float uy0 = obs_vy * 0.5f;
                float usq = ux0 * ux0 + uy0 * uy0;
                for (int i = 0; i < 9; ++i) {
                    float cu = cx[i] * ux0 + cy[i] * uy0;
                    f[y][x][i] = w[i] * (1.0f + 3.0f * cu + 4.5f * cu * cu - 1.5f * usq);
                }
                dye[y][x] = 0.55f;
            }
            if (is_obs) dye[y][x] = 0.0f;
            obstacle[y][x] = is_obs;
        }
    }
}

void lbm_init() {
    float rad = current_aoa_deg * 0.01745329f;
    float cos_a = cosf(rad);
    float sin_a = sinf(rad);

    for (int y = 0; y < NY; ++y) {
        for (int x = 0; x < NX; ++x) {
            obstacle[y][x] = point_in_naca0012(static_cast<float>(x), static_cast<float>(y),
                                               obs_x, obs_y, cos_a, sin_a) ? 1 : 0;

            float uy0 = 0.008f * sinf(static_cast<float>(y) * 0.45f);
            float ux0 = obstacle[y][x] ? 0.0f : U_IN;
            float usq = ux0 * ux0 + uy0 * uy0;

            bool stripe = ((y % 4) == 1 || (y % 4) == 2);
            dye[y][x] = obstacle[y][x] ? 0.0f : (stripe ? 0.85f : 0.16f);

            for (int i = 0; i < 9; ++i) {
                float cu = cx[i] * ux0 + cy[i] * uy0;
                f[y][x][i] = w[i] * (1.0f + 3.0f * cu + 4.5f * cu * cu - 1.5f * usq);
            }
        }
    }
}

void lbm_step(bool update_framebuffer, float inlet_perturbation, uint32_t step_idx) {
    for (int y = 0; y < NY; ++y) {
        for (int x = 0; x < NX; ++x) {
            if (obstacle[y][x]) {
                dye_next[y][x] = 0.0f;
                if (update_framebuffer) frame_buffer[y * NX + x] = 0;
                continue;
            }

            float* f_cell = f[y][x];

            float rho = f_cell[0] + f_cell[1] + f_cell[2] + f_cell[3] + f_cell[4]
                      + f_cell[5] + f_cell[6] + f_cell[7] + f_cell[8];
            float ux  = (f_cell[1] + f_cell[5] + f_cell[8]) - (f_cell[3] + f_cell[6] + f_cell[7]);
            float uy  = (f_cell[2] + f_cell[5] + f_cell[6]) - (f_cell[4] + f_cell[7] + f_cell[8]);

            bool valid = (rho >= 0.4f && rho <= 2.2f);
            if (valid) {
                float inv_rho = 1.0f / rho;
                ux *= inv_rho;
                uy *= inv_rho;
                valid = (ux >= -0.35f && ux <= 0.35f && uy >= -0.35f && uy <= 0.35f);
            }

            bool reset_cell = (x <= 1 || !valid);
            if (reset_cell) {
                rho = 1.0f;
                ux = U_IN;
                uy = inlet_perturbation;
            }

            float usq = ux * ux + uy * uy;
            float base = 1.0f - 1.5f * usq;

            for (int i = 0; i < 9; ++i) {
                float cu = cx[i] * ux + cy[i] * uy;
                float feq = w[i] * rho * (base + 3.0f * cu + 4.5f * cu * cu);
                f_cell[i] = reset_cell ? feq : (f_cell[i] + OMEGA * (feq - f_cell[i]));
            }

            if (x <= 2) {
                bool stripe = ((y % 4) == 1 || (y % 4) == 2);
                float pulse = 0.82f + 0.16f * sinf(static_cast<float>(step_idx) * 0.25f + static_cast<float>(y) * 0.6f);
                dye_next[y][x] = stripe ? pulse : 0.16f;
            } else {
                float adv_vx = (ux > 0.04f) ? ux : 0.08f;
                float px = static_cast<float>(x) - adv_vx * 5.0f;
                float py = static_cast<float>(y) - uy * 5.0f;

                if (!(px >= 0.0f)) px = 0.0f;
                if (px > NX - 1.001f) px = NX - 1.001f;
                if (!(py >= 0.0f)) py = 0.0f;
                if (py > NY - 1.001f) py = NY - 1.001f;

                int x0 = static_cast<int>(px);
                int y0 = static_cast<int>(py);
                float fx = px - static_cast<float>(x0);
                float fy = py - static_cast<float>(y0);

                float d00 = dye[y0][x0];
                float d10 = dye[y0][x0 + 1];
                float d01 = dye[y0 + 1][x0];
                float d11 = dye[y0 + 1][x0 + 1];

                float d_interp = (1.0f - fx) * ((1.0f - fy) * d00 + fy * d01)
                               + fx * ((1.0f - fy) * d10 + fy * d11);
                dye_next[y][x] = (d_interp >= 0.0f && d_interp <= 1.5f) ? d_interp : 0.25f;
            }

            if (update_framebuffer) {
                float vel_energy = (fabsf(ux - U_IN) + fabsf(uy)) * 3.8f;
                float visual = dye_next[y][x] * 0.85f + vel_energy;
                int val = static_cast<int>(visual * 245.0f) + 18;
                if (val > 255) val = 255;
                if (val < 1)   val = 1;
                frame_buffer[y * NX + x] = static_cast<uint8_t>(val);
            }
        }
    }

    std::memcpy(dye, dye_next, sizeof(dye));

    int idx_prev = 0, idx_curr = 1, idx_next = 2;
    std::memcpy(row_buf[idx_curr], f[0], sizeof(f[0]));
    std::memcpy(row_buf[idx_next], f[1], sizeof(f[1]));

    float force_x = 0.0f;
    float force_y = 0.0f;

    for (int y = 0; y < NY; ++y) {
        if (y > 0) {
            int tmp = idx_prev;
            idx_prev = idx_curr;
            idx_curr = idx_next;
            idx_next = tmp;
            if (y + 1 < NY) {
                std::memcpy(row_buf[idx_next], f[y + 1], sizeof(f[0]));
            }
        }

        for (int x = 0; x < NX; ++x) {
            if (obstacle[y][x]) continue;

            for (int i = 0; i < 9; ++i) {
                int src_x = x - cx[i];
                int src_y = y - cy[i];

                if (src_y < 0 || src_y >= NY) {
                    f[y][x][i] = row_buf[idx_curr][x][slip_y[i]];
                } else if (src_x < 0) {
                    f[y][x][i] = row_buf[idx_curr][0][i];
                } else if (src_x >= NX - 1) {
                    f[y][x][i] = row_buf[idx_curr][NX - 3][i];
                } else if (obstacle[src_y][src_x]) {
                    // Momentum Exchange Method: Kanat yüzeyine çarpan parçacıkların kuvvet integrasyonu
                    float cu_w = cx[i] * obs_vx + cy[i] * obs_vy;
                    float f_in = row_buf[idx_curr][x][opp[i]];
                    float f_out = f_in + 6.0f * w[i] * cu_w;
                    f[y][x][i] = f_out;

                    float dp = f_in + f_out;
                    force_x -= dp * static_cast<float>(cx[i]);
                    force_y -= dp * static_cast<float>(cy[i]);
                } else {
                    int r_idx = (cy[i] == 1) ? idx_prev : ((cy[i] == 0) ? idx_curr : idx_next);
                    f[y][x][i] = row_buf[r_idx][src_x][i];
                }
            }
        }
    }

    // Boyutsuz aerodinamik katsayılar: C_L ve C_D (q_inf = 0.5 * rho * U_IN^2 * CHORD)
    constexpr float inv_q_c = 1.0f / (0.5f * 1.0f * U_IN * U_IN * CHORD);
    float cd_inst = force_x * inv_q_c;
    float cl_inst = -force_y * inv_q_c; // Ekran Y ekseni aşağı olduğu için yukarı taşıma -force_y
    if (cd_inst >= -2.0f && cd_inst <= 5.0f) cd_filtered += (cd_inst - cd_filtered) * 0.15f;
    if (cl_inst >= -4.0f && cl_inst <= 6.0f) cl_filtered += (cl_inst - cl_filtered) * 0.15f;
}

int main() {
    system_init();
    mems_init();
    usb_cdc::init();
    lbm_init();

    uint32_t sub_step = 0;
    uint32_t led_div = 0;
    uint32_t phase = 0;

    while (true) {
        usb_cdc::poll();

        bool render = (sub_step == 0);
        if (render) {
            update_airfoil();
        }

        float perturb = 0.012f * sinf(static_cast<float>(phase) * 0.12f);
        lbm_step(render, perturb, phase);
        phase++;

        if (render) {
            usb_cdc::send_frame(frame_buffer, NX * NY, current_aoa_deg, cl_filtered, cd_filtered);
            if (++led_div >= 12) {
                GPIOD_ODR ^= (1U << 12);
                led_div = 0;
            }
        }

        if (++sub_step >= 4U) {
            sub_step = 0;
        }
    }
}

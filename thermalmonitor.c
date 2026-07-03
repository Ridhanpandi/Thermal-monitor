/*
 * ============================================================
 *  Chip Thermal Zone Monitoring System
 *  Author  : Your Name
 *  Language: C
 *  Desc    : Simulates multi-zone chip temperature sensors
 *            across core, cache, and I/O regions. Applies
 *            ADC calibration, triggers threshold alerts,
 *            logs data to file, and generates reports.
 * ============================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* ─── Constants ──────────────────────────────────────────── */
#define MAX_ZONES        6
#define MAX_READINGS     50
#define LOG_FILE         "thermal_log.txt"
#define REPORT_FILE      "thermal_report.txt"

/* ADC Calibration constants */
#define ADC_RESOLUTION   1024     /* 10-bit ADC: 0 to 1023       */
#define ADC_VREF         3.3f     /* Reference voltage (V)        */
#define SENSOR_OFFSET    (-40.0f) /* Sensor offset in Celsius     */
#define SENSOR_SCALE     100.0f   /* Sensor scale factor          */

/* Temperature thresholds (Celsius) */
#define TEMP_NORMAL      75.0f
#define TEMP_WARNING     85.0f
#define TEMP_CRITICAL    95.0f

/* ─── Enums ──────────────────────────────────────────────── */
typedef enum {
    STATUS_NORMAL   = 0,
    STATUS_WARNING  = 1,
    STATUS_CRITICAL = 2
} TempStatus;

typedef enum {
    ZONE_CORE_0 = 0,
    ZONE_CORE_1,
    ZONE_CACHE,
    ZONE_IO,
    ZONE_POWER,
    ZONE_MEMORY
} ZoneID;

/* ─── Data Structures ────────────────────────────────────── */

/* Single temperature reading */
typedef struct {
    int       reading_id;
    int       adc_raw;          /* Raw ADC value (0-1023)        */
    float     voltage;          /* Converted voltage             */
    float     temperature;      /* Calibrated temperature (°C)   */
    TempStatus status;          /* Normal / Warning / Critical   */
    char      timestamp[32];    /* Time of reading               */
} TempReading;

/* A single thermal zone (e.g. Core 0, Cache, I/O) */
typedef struct {
    ZoneID      id;
    char        name[32];
    float       threshold_warn;
    float       threshold_crit;
    TempReading readings[MAX_READINGS];
    int         reading_count;
    float       min_temp;
    float       max_temp;
    float       avg_temp;
    int         alert_count;
} ThermalZone;

/* Full chip thermal snapshot */
typedef struct {
    ThermalZone zones[MAX_ZONES];
    int         zone_count;
    int         total_alerts;
} ChipThermal;

/* ─── Function Prototypes ────────────────────────────────── */
void        chip_init(ChipThermal *chip);
float       adc_to_temperature(int adc_raw);
TempStatus  get_status(float temp, float warn, float crit);
const char* status_label(TempStatus s);
void        simulate_reading(ThermalZone *zone, int reading_id, int adc_raw);
void        compute_zone_stats(ThermalZone *zone);
void        print_zone_map(const ChipThermal *chip);
void        print_zone_detail(const ThermalZone *zone);
void        log_to_file(const ChipThermal *chip);
void        generate_report(const ChipThermal *chip);
void        print_divider(void);
void        get_timestamp(char *buf, size_t len);

/* ─── ADC Calibration ────────────────────────────────────── */
/*
 * WHY: Real sensors output an analog voltage that is converted
 * by an ADC to a digital value. We apply a calibration formula
 * to convert that raw ADC count into a real temperature:
 *
 *   voltage     = (adc_raw / ADC_RESOLUTION) * ADC_VREF
 *   temperature = (voltage * SENSOR_SCALE) + SENSOR_OFFSET
 *
 * This mirrors exactly what embedded firmware does when reading
 * a temperature sensor register on a real chip.
 */
float adc_to_temperature(int adc_raw) {
    float voltage = ((float)adc_raw / (float)ADC_RESOLUTION) * ADC_VREF;
    float temp    = (voltage * SENSOR_SCALE) + SENSOR_OFFSET;
    return temp;
}

/* ─── Status Classifier ──────────────────────────────────── */
TempStatus get_status(float temp, float warn, float crit) {
    if (temp >= crit)  return STATUS_CRITICAL;
    if (temp >= warn)  return STATUS_WARNING;
    return STATUS_NORMAL;
}

const char* status_label(TempStatus s) {
    switch (s) {
        case STATUS_NORMAL:   return "NORMAL  ";
        case STATUS_WARNING:  return "WARNING ";
        case STATUS_CRITICAL: return "CRITICAL";
        default:              return "UNKNOWN ";
    }
}

/* ─── Timestamp ──────────────────────────────────────────── */
void get_timestamp(char *buf, size_t len) {
    time_t now = time(NULL);
    struct tm *t = localtime(&now);
    strftime(buf, len, "%Y-%m-%d %H:%M:%S", t);
}

/* ─── Chip Initialization ────────────────────────────────── */
/*
 * WHY: Each zone on a real chip has a different thermal
 * budget. Cores run hotter than I/O blocks. We set
 * per-zone thresholds to reflect this.
 */
void chip_init(ChipThermal *chip) {
    chip->zone_count   = MAX_ZONES;
    chip->total_alerts = 0;

    /* Zone 0: Core 0 */
    chip->zones[0].id              = ZONE_CORE_0;
    strcpy(chip->zones[0].name,      "Core 0");
    chip->zones[0].threshold_warn  = 85.0f;
    chip->zones[0].threshold_crit  = 95.0f;
    chip->zones[0].reading_count   = 0;
    chip->zones[0].alert_count     = 0;

    /* Zone 1: Core 1 */
    chip->zones[1].id              = ZONE_CORE_1;
    strcpy(chip->zones[1].name,      "Core 1");
    chip->zones[1].threshold_warn  = 85.0f;
    chip->zones[1].threshold_crit  = 95.0f;
    chip->zones[1].reading_count   = 0;
    chip->zones[1].alert_count     = 0;

    /* Zone 2: Cache */
    chip->zones[2].id              = ZONE_CACHE;
    strcpy(chip->zones[2].name,      "L2 Cache");
    chip->zones[2].threshold_warn  = 80.0f;
    chip->zones[2].threshold_crit  = 90.0f;
    chip->zones[2].reading_count   = 0;
    chip->zones[2].alert_count     = 0;

    /* Zone 3: I/O */
    chip->zones[3].id              = ZONE_IO;
    strcpy(chip->zones[3].name,      "I/O Block");
    chip->zones[3].threshold_warn  = 75.0f;
    chip->zones[3].threshold_crit  = 85.0f;
    chip->zones[3].reading_count   = 0;
    chip->zones[3].alert_count     = 0;

    /* Zone 4: Power */
    chip->zones[4].id              = ZONE_POWER;
    strcpy(chip->zones[4].name,      "Power Mgmt");
    chip->zones[4].threshold_warn  = 80.0f;
    chip->zones[4].threshold_crit  = 92.0f;
    chip->zones[4].reading_count   = 0;
    chip->zones[4].alert_count     = 0;

    /* Zone 5: Memory */
    chip->zones[5].id              = ZONE_MEMORY;
    strcpy(chip->zones[5].name,      "Memory Ctrl");
    chip->zones[5].threshold_warn  = 78.0f;
    chip->zones[5].threshold_crit  = 88.0f;
    chip->zones[5].reading_count   = 0;
    chip->zones[5].alert_count     = 0;

    /* Init min/max */
    for (int i = 0; i < MAX_ZONES; i++) {
        chip->zones[i].min_temp = 999.0f;
        chip->zones[i].max_temp = -999.0f;
        chip->zones[i].avg_temp = 0.0f;
    }

    printf("  [INIT] Chip thermal system initialized with %d zones\n",
           MAX_ZONES);
}

/* ─── Simulate a Reading ─────────────────────────────────── */
/*
 * WHY: Takes a raw ADC value, converts it to temperature,
 * classifies its status, logs timestamp, and triggers
 * an alert if thresholds are exceeded.
 */
void simulate_reading(ThermalZone *zone, int reading_id, int adc_raw) {
    if (zone->reading_count >= MAX_READINGS) return;

    TempReading *r = &zone->readings[zone->reading_count];
    r->reading_id  = reading_id;
    r->adc_raw     = adc_raw;
    r->voltage     = ((float)adc_raw / (float)ADC_RESOLUTION) * ADC_VREF;
    r->temperature = adc_to_temperature(adc_raw);
    r->status      = get_status(r->temperature,
                                zone->threshold_warn,
                                zone->threshold_crit);
    get_timestamp(r->timestamp, sizeof(r->timestamp));

    /* Alert if not normal */
    if (r->status != STATUS_NORMAL) {
        zone->alert_count++;
        printf("  [ALERT] %-12s | %s | %.1f°C > threshold!\n",
               zone->name, status_label(r->status), r->temperature);
    }

    zone->reading_count++;
}

/* ─── Compute Zone Statistics ────────────────────────────── */
void compute_zone_stats(ThermalZone *zone) {
    if (zone->reading_count == 0) return;

    float sum = 0.0f;
    zone->min_temp = zone->readings[0].temperature;
    zone->max_temp = zone->readings[0].temperature;

    for (int i = 0; i < zone->reading_count; i++) {
        float t = zone->readings[i].temperature;
        sum += t;
        if (t < zone->min_temp) zone->min_temp = t;
        if (t > zone->max_temp) zone->max_temp = t;
    }
    zone->avg_temp = sum / zone->reading_count;
}

/* ─── Print Zone Map ─────────────────────────────────────── */
/*
 * WHY: Visual map lets engineers instantly see which zones
 * are healthy and which need attention — just like a real
 * thermal management dashboard on a fab tool.
 */
void print_zone_map(const ChipThermal *chip) {
    printf("\n  CHIP THERMAL ZONE MAP\n");
    printf("  [Last Reading per Zone]\n\n");
    printf("  ┌────────────────────────────────────────────┐\n");
    printf("  │                  CHIP DIE                  │\n");
    printf("  ├──────────────┬─────────────────────────────┤\n");

    for (int i = 0; i < chip->zone_count; i++) {
        const ThermalZone *z = &chip->zones[i];
        if (z->reading_count == 0) continue;

        const TempReading *last = &z->readings[z->reading_count - 1];
        const char *icon = (last->status == STATUS_CRITICAL) ? "🔴" :
                           (last->status == STATUS_WARNING)  ? "🟡" : "🟢";

        printf("  │ %-12s │ %s %.1f°C  %-10s     │\n",
               z->name, icon, last->temperature,
               status_label(last->status));
    }
    printf("  └──────────────┴─────────────────────────────┘\n");
}

/* ─── Print Zone Detail ──────────────────────────────────── */
void print_zone_detail(const ThermalZone *zone) {
    print_divider();
    printf("  Zone     : %s\n", zone->name);
    printf("  Warn / Crit Threshold : %.1f°C / %.1f°C\n",
           zone->threshold_warn, zone->threshold_crit);
    printf("  Readings : %d\n", zone->reading_count);
    printf("  Min Temp : %.2f°C\n", zone->min_temp);
    printf("  Max Temp : %.2f°C\n", zone->max_temp);
    printf("  Avg Temp : %.2f°C\n", zone->avg_temp);
    printf("  Alerts   : %d\n", zone->alert_count);
    print_divider();

    printf("  %-5s %-6s %-8s %-10s %s\n",
           "ID", "ADC", "Voltage", "Temp(°C)", "Status");
    printf("  ");
    for (int i = 0; i < 48; i++) printf("-");
    printf("\n");

    for (int i = 0; i < zone->reading_count; i++) {
        const TempReading *r = &zone->readings[i];
        printf("  %-5d %-6d %-8.3f %-10.2f %s\n",
               r->reading_id, r->adc_raw, r->voltage,
               r->temperature, status_label(r->status));
    }
}

/* ─── Log to File ────────────────────────────────────────── */
void log_to_file(const ChipThermal *chip) {
    FILE *fp = fopen(LOG_FILE, "w");
    if (!fp) { printf("  [LOG] ERROR: Could not create log file\n"); return; }

    fprintf(fp, "CHIP THERMAL LOG\n");
    fprintf(fp, "================\n\n");

    for (int i = 0; i < chip->zone_count; i++) {
        const ThermalZone *z = &chip->zones[i];
        fprintf(fp, "Zone: %s\n", z->name);
        fprintf(fp, "%-5s %-6s %-8s %-10s %-10s %s\n",
                "ID","ADC","Voltage","Temp(C)","Status","Timestamp");
        for (int j = 0; j < z->reading_count; j++) {
            const TempReading *r = &z->readings[j];
            fprintf(fp, "%-5d %-6d %-8.3f %-10.2f %-10s %s\n",
                    r->reading_id, r->adc_raw, r->voltage,
                    r->temperature, status_label(r->status), r->timestamp);
        }
        fprintf(fp, "\n");
    }

    fclose(fp);
    printf("  [LOG] Thermal log saved to: %s\n", LOG_FILE);
}

/* ─── Generate Report ────────────────────────────────────── */
void generate_report(const ChipThermal *chip) {
    FILE *fp = fopen(REPORT_FILE, "w");
    if (!fp) { printf("  [REPORT] ERROR: Could not create report\n"); return; }

    fprintf(fp, "==============================================\n");
    fprintf(fp, "     CHIP THERMAL ZONE SUMMARY REPORT        \n");
    fprintf(fp, "==============================================\n\n");

    int total_alerts = 0;
    for (int i = 0; i < chip->zone_count; i++) {
        const ThermalZone *z = &chip->zones[i];
        fprintf(fp, "Zone          : %s\n", z->name);
        fprintf(fp, "Min Temp      : %.2f C\n", z->min_temp);
        fprintf(fp, "Max Temp      : %.2f C\n", z->max_temp);
        fprintf(fp, "Avg Temp      : %.2f C\n", z->avg_temp);
        fprintf(fp, "Alerts Fired  : %d\n", z->alert_count);

        const TempReading *last = &z->readings[z->reading_count - 1];
        fprintf(fp, "Final Status  : %s\n", status_label(last->status));
        fprintf(fp, "----------------------------------------------\n");
        total_alerts += z->alert_count;
    }

    fprintf(fp, "\nTotal Alerts Across All Zones: %d\n", total_alerts);
    fprintf(fp, "==============================================\n");
    fclose(fp);
    printf("  [REPORT] Summary report saved to: %s\n", REPORT_FILE);
}

void print_divider(void) {
    printf("  ");
    for (int i = 0; i < 54; i++) printf("─");
    printf("\n");
}

/* ─── Simulated ADC Readings ─────────────────────────────── */
/*
 * WHY: In a real chip, these values come from hardware
 * sensor registers. Here we hardcode realistic ADC values
 * to simulate different thermal scenarios per zone.
 */
int zone_adc_data[MAX_ZONES][8] = {
    /* Core 0  — high load, some critical readings */
    {680, 710, 730, 760, 780, 800, 820, 810},
    /* Core 1  — moderate load */
    {640, 660, 670, 690, 700, 710, 695, 685},
    /* L2 Cache — steady, one warning */
    {600, 610, 620, 640, 660, 670, 680, 665},
    /* I/O Block — low temperature */
    {520, 530, 540, 535, 545, 550, 555, 548},
    /* Power Mgmt — moderate with spikes */
    {650, 670, 690, 720, 740, 760, 745, 730},
    /* Memory Ctrl — stable */
    {580, 590, 600, 605, 610, 615, 608, 600}
};

/* ─── Main ───────────────────────────────────────────────── */
int main(void) {
    printf("\n");
    printf("=======================================================\n");
    printf("     CHIP THERMAL ZONE MONITORING SYSTEM  v1.0         \n");
    printf("=======================================================\n\n");

    ChipThermal chip;
    chip_init(&chip);
    printf("\n");

    /* ── Phase 1: Simulate readings for all zones ── */
    printf(">>> PHASE 1: Simulating sensor readings\n\n");

    int num_readings = 8;
    for (int r = 0; r < num_readings; r++) {
        printf("  -- Reading cycle %d --\n", r + 1);
        for (int z = 0; z < MAX_ZONES; z++) {
            simulate_reading(&chip.zones[z], r + 1, zone_adc_data[z][r]);
        }
    }

    /* ── Phase 2: Compute stats per zone ── */
    printf("\n>>> PHASE 2: Computing zone statistics\n");
    for (int i = 0; i < MAX_ZONES; i++) {
        compute_zone_stats(&chip.zones[i]);
    }
    printf("  Done.\n");

    /* ── Phase 3: Print zone map ── */
    printf("\n>>> PHASE 3: Chip thermal map\n");
    print_zone_map(&chip);

    /* ── Phase 4: Print detailed report per zone ── */
    printf("\n>>> PHASE 4: Detailed zone readings\n");
    for (int i = 0; i < MAX_ZONES; i++) {
        print_zone_detail(&chip.zones[i]);
    }

    /* ── Phase 5: Log and report ── */
    printf("\n>>> PHASE 5: Saving logs and reports\n\n");
    log_to_file(&chip);
    generate_report(&chip);

    /* ── Summary ── */
    int total_alerts = 0;
    for (int i = 0; i < MAX_ZONES; i++)
        total_alerts += chip.zones[i].alert_count;

    printf("\n");
    printf("=======================================================\n");
    printf("  MONITORING COMPLETE\n");
    printf("  Zones Monitored : %d\n", MAX_ZONES);
    printf("  Total Readings  : %d\n", MAX_ZONES * num_readings);
    printf("  Total Alerts    : %d\n", total_alerts);
    printf("=======================================================\n\n");

    return 0;
}
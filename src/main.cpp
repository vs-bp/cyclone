/* -------------------------------------------------------------------------- */
/*                                   Preface                                  */
/* -------------------------------------------------------------------------- */
//
/* --------------------------- Naming Conventions --------------------------- */
// In general cases:
// hwm = Main MCU-specific interface functions
// hwc = Camera MCU-specific interface functions
//
// mfv = Main MCU, flight vehicle.
// mgs = Main MCU, ground station
// cfv = Camera MCU, flight vehicle.
// cgs = Camera MCU, ground station

/* ------------------------------- V1 Programs ------------------------------ */
#ifdef ENV_CYCLONE_V1_FV_MAIN
    #include <program_v1/program_mfv.hpp>
    void setup() { program_mfv(); }
    void loop() { ESP.restart(); }
#endif
#ifdef ENV_CYCLONE_V1_GS_MAIN
    #include <program_v1/program_mgs.hpp>
    void setup() { program_mgs(); }
    void loop() { ESP.restart(); }
#endif
#ifdef ENV_CYCLONE_V1_GS_CAM
    #include <program_v1/program_cgs.hpp>
    void setup() { program_cgs(); }
    void loop() { ESP.restart(); }
#endif


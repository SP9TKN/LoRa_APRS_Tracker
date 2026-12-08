#ifndef TOCALL_H_
#define TOCALL_H_

// 08.12 SP9TKN (uzytkownik: "APZTKN jako eksperymentalny dla tdecka rowniez, z powodu statystyk urzadzen w sieci aprs"):
// adres docelowy (TOCALL) ramek APRS. APZxxx = pula eksperymentalna - aprs.fi i statystyki urzadzen nie licza
// przerobionego firmware'u jako oryginalnego trackera CA2RXU (APLRT1). Inne plytki bez zmian.
#ifndef APRS_TOCALL
    #if defined(TTGO_T_DECK_PLUS)
        #define APRS_TOCALL "APZTKN"
    #else
        #define APRS_TOCALL "APLRT1"
    #endif
#endif

#endif

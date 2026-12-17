#ifndef COUNTRY_H
#define COUNTRY_H

// RESONIK R7 (custom): the country of a callsign, for the FT8/FT4 page.
// A compact version of the prefix table the Web Control Decodes tab uses:
// longest prefix wins, so UA9 is Asiatic Russia rather than Ukraine and
// KH6 is Hawaii rather than the USA. The result is an ISO 3166-1 code
// ("RO", "DL" -> "DE", ...), which is what the radio has room to show.
//
// Portable calls rule, as in the Web Control page: for W1ABC/VP2E the home
// call is not the country prefix, so a short non-special segment wins over
// the longest one; for YO5BDL/P the long segment wins.

#include <string.h>
#include <ctype.h>

static const char *const countryTable[] =
{
  "EP:IR", "EQ:IR", "A6:AE", "A4:OM", "A7:QA", "A9:BH", "9K:KW", "HZ:SA",
  "7Z:SA", "YI:IQ", "4X:IL", "4Z:IL", "JY:JO", "OD:LB", "YK:SY", "TA:TR",
  "TC:TR", "YM:TR", "SU:EG", "AP:PK", "VU:IN", "4S:LK", "YA:AF", "EX:KG",
  "EY:TJ", "EZ:TM", "UK:UZ", "UN:KZ", "4L:GE", "EK:AM", "4J:AZ", "4K:AZ",
  "UA9:RU", "UA0:RU", "RA9:RU", "RA0:RU", "R9:RU", "R0:RU", "UA:RU", "RA:RU",
  "RU:RU", "RV:RU", "RW:RU", "RX:RU", "RZ:RU", "R:RU", "UR:UA", "UT:UA",
  "US:UA", "UX:UA", "UY:UA", "UZ:UA", "EU:BY", "EW:BY", "ER:MD", "SP:PL",
  "SQ:PL", "SN:PL", "OK:CZ", "OL:CZ", "OM:SK", "HA:HU", "HG:HU", "YO:RO",
  "YP:RO", "LZ:BG", "SV:GR", "SX:GR", "5B:CY", "C4:CY", "9A:HR", "S5:SI",
  "E7:BA", "YU:RS", "YT:RS", "4O:ME", "Z3:MK", "ZA:AL", "I:IT", "IS0:IT",
  "IT9:IT", "9H:MT", "HB0:LI", "HB:CH", "OE:AT", "DL:DE", "DK:DE", "DJ:DE",
  "DF:DE", "DG:DE", "DH:DE", "DB:DE", "DC:DE", "DD:DE", "DM:DE", "DO:DE",
  "DA:DE", "F:FR", "TM:FR", "ON:BE", "OO:BE", "OT:BE", "PA:NL", "PB:NL",
  "PD:NL", "PE:NL", "PH:NL", "LX:LU", "G:GB", "M:GB", "2E:GB", "GW:GB",
  "MW:GB", "GM:GB", "MM:GB", "GI:GB", "MI:GB", "EI:IE", "EJ:IE", "EA8:ES",
  "EA6:ES", "EA:ES", "EB:ES", "EC:ES", "ED:ES", "EE:ES", "CT3:PT", "CU:PT",
  "CT:PT", "CS:PT", "OH:FI", "OG:FI", "SM:SE", "SA:SE", "SE:SE", "SK:SE",
  "LA:NO", "LB:NO", "OZ:DK", "OU:DK", "OX:GL", "TF:IS", "ES:EE", "YL:LV",
  "LY:LT", "K:US", "W:US", "N:US", "AA:US", "AB:US", "AC:US", "AD:US",
  "AE:US", "AF:US", "AG:US", "AI:US", "AJ:US", "AK:US", "KH6:US", "KL:US",
  "KP4:PR", "VE:CA", "VA:CA", "VO:CA", "VY:CA", "XE:MX", "XF:MX", "PY:BR",
  "PP:BR", "PQ:BR", "PR:BR", "PS:BR", "PT:BR", "PU:BR", "LU:AR", "LW:AR",
  "CE:CL", "CX:UY", "ZP:PY", "OA:PE", "HK:CO", "YV:VE", "HC:EC", "CP:BO",
  "TI:CR", "HP:PA", "CO:CU", "CM:CU", "HI:DO", "JA:JP", "JE:JP", "JF:JP",
  "JG:JP", "JH:JP", "JI:JP", "JJ:JP", "JK:JP", "JL:JP", "JM:JP", "JN:JP",
  "JO:JP", "JP:JP", "JQ:JP", "JR:JP", "JS:JP", "7J:JP", "7K:JP", "7L:JP",
  "7M:JP", "7N:JP", "8J:JP", "HL:KR", "DS:KR", "6K:KR", "BV:TW", "BY:CN",
  "BG:CN", "BH:CN", "BD:CN", "BA:CN", "BI:CN", "VR:HK", "XX9:MO", "HS:TH",
  "E2:TH", "9M:MY", "9V:SG", "YB:ID", "YC:ID", "YD:ID", "YE:ID", "YF:ID",
  "YG:ID", "YH:ID", "PK:ID", "PL:ID", "PM:ID", "PN:ID", "PO:ID", "7A:ID",
  "7B:ID", "7C:ID", "7D:ID", "7E:ID", "7F:ID", "7G:ID", "7H:ID", "7I:ID",
  "8A:ID", "8B:ID", "8C:ID", "8D:ID", "8E:ID", "8F:ID", "8G:ID", "8H:ID",
  "8I:ID", "DU:PH", "DV:PH", "DW:PH", "XV:VN", "3W:VN", "XU:KH", "S2:BD",
  "9N:NP", "VK:AU", "ZL:NZ", "ZS:ZA", "ZR:ZA", "ZU:ZA", "5Z:KE", "5H:TZ",
  "5X:UG", "9J:ZM", "Z2:ZW", "V5:NA", "A2:BW", "7Q:MW", "C9:MZ", "5R:MG",
  "3B8:MU", "FR:RE", "ET:ET", "ST:SD", "5A:LY", "3V:TN", "7X:DZ", "CN:MA",
  "6W:SN", "9G:GH", "5N:NG", "TJ:CM", "D2:AO", "9Q:CD",
};

static inline const char *countryIsoForCall(const char *call)
{
  if(!call || !call[0] || call[0] == '<') return(NULL);

  // Upper-case, drop the angle brackets of a hashed callsign
  char base[16];
  int n = 0;
  for(const char *p = call; *p && n < (int)sizeof(base) - 1; p++)
  {
    if(*p == '<' || *p == '>') continue;
    base[n++] = (char)toupper((unsigned char)*p);
  }
  base[n] = 0;
  if(!n || base[0] == '<') return(NULL);

  // A portable call: use the home call unless the country prefix is the
  // short part (W1ABC/VP2E is Anguilla, YO5BDL/P is Romania)
  char *slash = strchr(base, '/');
  if(slash)
  {
    char *seg[4];
    int segn = 0;
    seg[segn++] = base;
    for(char *p = base; *p && segn < 4; p++)
      if(*p == '/') { *p = 0; seg[segn++] = p + 1; }

    char *longest = seg[0];
    for(int i = 1; i < segn; i++)
      if(strlen(seg[i]) > strlen(longest)) longest = seg[i];

    char *pick = NULL;
    for(int i = 0; i < segn; i++)
    {
      size_t l = strlen(seg[i]);
      if(seg[i] == longest || l == 0 || l > 4) continue;
      if(!strcmp(seg[i], "P") || !strcmp(seg[i], "M") || !strcmp(seg[i], "MM") ||
         !strcmp(seg[i], "AM") || !strcmp(seg[i], "QRP") || !strcmp(seg[i], "A") ||
         (l == 1 && isdigit((unsigned char)seg[i][0]))) continue;
      pick = seg[i];
      break;
    }
    char chosen[16];
    strncpy(chosen, pick ? pick : longest, sizeof(chosen) - 1);
    chosen[sizeof(chosen) - 1] = 0;
    strcpy(base, chosen);
  }

  const char *iso = NULL;
  size_t best = 0;
  for(size_t i = 0; i < sizeof(countryTable) / sizeof(countryTable[0]); i++)
  {
    const char *colon = strchr(countryTable[i], ':');
    size_t l = colon ? (size_t)(colon - countryTable[i]) : 0;
    if(l > best && !strncmp(base, countryTable[i], l))
    {
      best = l;
      iso = colon + 1;
    }
  }
  return(iso);
}

// R8: the country in words, for the details card of a decode. The table covers
// the flags in Flags.h; a country without an entry is shown by its code.
static const char *const countryNames[][2] =
{
  { "AE", "United Arab Emirates" }, { "AF", "Afghanistan" },
  { "AL", "Albania" }, { "AM", "Armenia" }, { "AO", "Angola" },
  { "AR", "Argentina" }, { "AT", "Austria" }, { "AU", "Australia" },
  { "AZ", "Azerbaijan" }, { "BA", "Bosnia & Herzegovina" },
  { "BD", "Bangladesh" }, { "BE", "Belgium" }, { "BG", "Bulgaria" },
  { "BH", "Bahrain" }, { "BO", "Bolivia" }, { "BR", "Brazil" },
  { "BW", "Botswana" }, { "BY", "Belarus" }, { "CA", "Canada" },
  { "CD", "DR Congo" }, { "CH", "Switzerland" }, { "CL", "Chile" },
  { "CM", "Cameroon" }, { "CN", "China" }, { "CO", "Colombia" },
  { "CR", "Costa Rica" }, { "CU", "Cuba" }, { "CY", "Cyprus" },
  { "CZ", "Czechia" }, { "DE", "Germany" }, { "DK", "Denmark" },
  { "DO", "Dominican Republic" }, { "DZ", "Algeria" }, { "EC", "Ecuador" },
  { "EE", "Estonia" }, { "EG", "Egypt" }, { "ES", "Spain" },
  { "ET", "Ethiopia" }, { "FI", "Finland" }, { "FR", "France" },
  { "GB", "United Kingdom" }, { "GE", "Georgia" }, { "GH", "Ghana" },
  { "GL", "Greenland" }, { "GR", "Greece" }, { "HK", "Hong Kong" },
  { "HR", "Croatia" }, { "HU", "Hungary" }, { "ID", "Indonesia" },
  { "IE", "Ireland" }, { "IL", "Israel" }, { "IN", "India" },
  { "IQ", "Iraq" }, { "IR", "Iran" }, { "IS", "Iceland" },
  { "IT", "Italy" }, { "JO", "Jordan" }, { "JP", "Japan" },
  { "KE", "Kenya" }, { "KG", "Kyrgyzstan" }, { "KH", "Cambodia" },
  { "KR", "South Korea" }, { "KW", "Kuwait" }, { "KZ", "Kazakhstan" },
  { "LB", "Lebanon" }, { "LI", "Liechtenstein" }, { "LK", "Sri Lanka" },
  { "LT", "Lithuania" }, { "LU", "Luxembourg" }, { "LV", "Latvia" },
  { "LY", "Libya" }, { "MA", "Morocco" }, { "MD", "Moldova" },
  { "ME", "Montenegro" }, { "MG", "Madagascar" }, { "MK", "North Macedonia" },
  { "MO", "Macao" }, { "MT", "Malta" }, { "MU", "Mauritius" },
  { "MW", "Malawi" }, { "MX", "Mexico" }, { "MY", "Malaysia" },
  { "MZ", "Mozambique" }, { "NA", "Namibia" }, { "NG", "Nigeria" },
  { "NL", "Netherlands" }, { "NO", "Norway" }, { "NP", "Nepal" },
  { "NZ", "New Zealand" }, { "OM", "Oman" }, { "PA", "Panama" },
  { "PE", "Peru" }, { "PH", "Philippines" }, { "PK", "Pakistan" },
  { "PL", "Poland" }, { "PR", "Puerto Rico" }, { "PT", "Portugal" },
  { "PY", "Paraguay" }, { "QA", "Qatar" }, { "RE", "Reunion" },
  { "RO", "Romania" }, { "RS", "Serbia" }, { "RU", "Russia" },
  { "SA", "Saudi Arabia" }, { "SD", "Sudan" }, { "SE", "Sweden" },
  { "SG", "Singapore" }, { "SI", "Slovenia" }, { "SK", "Slovakia" },
  { "SN", "Senegal" }, { "SY", "Syria" }, { "TH", "Thailand" },
  { "TJ", "Tajikistan" }, { "TM", "Turkmenistan" }, { "TN", "Tunisia" },
  { "TR", "Turkey" }, { "TW", "Taiwan" }, { "TZ", "Tanzania" },
  { "UA", "Ukraine" }, { "UG", "Uganda" }, { "US", "United States" },
  { "UY", "Uruguay" }, { "UZ", "Uzbekistan" }, { "VE", "Venezuela" },
  { "VN", "Vietnam" }, { "ZA", "South Africa" }, { "ZM", "Zambia" },
  { "ZW", "Zimbabwe" },
};

static inline const char *countryNameForIso(const char *iso)
{
  if(!iso || !iso[0] || !iso[1]) return(NULL);
  for(size_t i = 0; i < sizeof(countryNames) / sizeof(countryNames[0]); i++)
    if(toupper((unsigned char)iso[0]) == countryNames[i][0][0] &&
       toupper((unsigned char)iso[1]) == countryNames[i][0][1])
      return(countryNames[i][1]);
  return(NULL);
}

#endif // COUNTRY_H

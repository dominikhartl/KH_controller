#include "checked_preferences.h"
#include <cassert>
int main(){
 CheckedPreferences prefs;
 prefs.resetWriteStatus();prefs.putFloat("value",1);assert(prefs.writesSucceeded());
 Preferences::fail=true;prefs.putFloat("value",2);assert(!prefs.writesSucceeded());
 Preferences::fail=false;prefs.putFloat("value",3);assert(!prefs.writesSucceeded());
 prefs.resetWriteStatus();prefs.putBytes("blob","hello",5);assert(prefs.writesSucceeded());
 Preferences::fail=true;prefs.putBytes("blob","hello",5);assert(!prefs.writesSucceeded());
}

// SPDX-License-Identifier: GPL-3.0-or-later
#include "ps2rt/state_file.hpp"

#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>

namespace ps2rt {

namespace {

constexpr char kMagic[8] = {'T', 'O', 'P', 'S', 'T', 'A', 'T', 'E'};

struct Header {
  char magic[8];
  std::uint32_t version;
  std::uint32_t console;  // the first four characters of the console name
  std::uint64_t key, size, checksum;
  std::int64_t when;
};

std::uint64_t fnv(const std::uint8_t* p, std::size_t n) {
  std::uint64_t h = 0xcbf29ce484222325ull;
  for (std::size_t i = 0; i < n; ++i) h = (h ^ p[i]) * 0x100000001b3ull;
  return h;
}

std::uint32_t tag(const std::string& console) {
  std::uint32_t t = 0;
  for (std::size_t i = 0; i < 4 && i < console.size(); ++i) t |= static_cast<std::uint32_t>(static_cast<unsigned char>(console[i])) << (8 * i);
  return t;
}

}  // namespace

StateFiles::StateFiles(std::string dir, std::string console, std::uint64_t key, std::uint32_t version)
    : dir_(std::move(dir)), console_(std::move(console)), key_(key), version_(version) {}

std::string StateFiles::path(int slot) const {
  return (std::filesystem::path(dir_) / "states" / (console_ + "-slot" + std::to_string(slot) + ".state")).string();
}

bool StateFiles::write(int slot, const std::vector<std::uint8_t>& payload, std::string& error) const {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::create_directories(fs::path(dir_) / "states", ec);
  const std::string final_path = path(slot), tmp = final_path + ".tmp";
  Header h{};
  std::memcpy(h.magic, kMagic, 8);
  h.version = version_;
  h.console = tag(console_);
  h.key = key_;
  h.size = payload.size();
  h.checksum = fnv(payload.data(), payload.size());
  h.when = static_cast<std::int64_t>(std::time(nullptr));
  std::FILE* f = std::fopen(tmp.c_str(), "wb");
  if (!f) {
    error = tmp + ": cannot write";
    return false;
  }
  const bool ok = std::fwrite(&h, sizeof h, 1, f) == 1 && (payload.empty() || std::fwrite(payload.data(), 1, payload.size(), f) == payload.size());
  if (std::fclose(f) != 0 || !ok) {
    fs::remove(tmp, ec);
    error = tmp + ": write failed";
    return false;
  }
  fs::rename(tmp, final_path, ec);
  if (ec) {
    fs::remove(tmp, ec);
    error = final_path + ": " + ec.message();
    return false;
  }
  return true;
}

StateRead StateFiles::read(int slot, std::vector<std::uint8_t>& payload) const {
  std::FILE* f = std::fopen(path(slot).c_str(), "rb");
  if (!f) return StateRead::Missing;
  Header h{};
  StateRead result = StateRead::Corrupt;
  if (std::fread(&h, sizeof h, 1, f) == 1 && std::memcmp(h.magic, kMagic, 8) == 0 && h.console == tag(console_)) {
    if (h.version != version_) {
      result = StateRead::OtherVersion;
    } else if (h.key != key_) {
      result = StateRead::OtherGame;
    } else if (h.size < (1ull << 31)) {
      payload.resize(static_cast<std::size_t>(h.size));
      if ((payload.empty() || std::fread(payload.data(), 1, payload.size(), f) == payload.size()) && std::fgetc(f) == EOF && fnv(payload.data(), payload.size()) == h.checksum)
        result = StateRead::Ok;
    }
  }
  std::fclose(f);
  if (result != StateRead::Ok) payload.clear();
  return result;
}

StateSlotStat StateFiles::stat(int slot) const {
  StateSlotStat s;
  std::FILE* f = std::fopen(path(slot).c_str(), "rb");
  if (!f) return s;
  Header h{};
  if (std::fread(&h, sizeof h, 1, f) == 1 && std::memcmp(h.magic, kMagic, 8) == 0 && h.console == tag(console_)) {
    s.used = true;
    s.when = h.when;
  }
  std::fclose(f);
  return s;
}

std::string state_time_text(std::int64_t when, bool french) {
  static const char* const en[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
  static const char* const fr[] = {"janv.", "févr.", "mars", "avr.", "mai", "juin", "juil.", "août", "sept.", "oct.", "nov.", "déc."};
  const std::time_t t = static_cast<std::time_t>(when);
  std::tm tm{};
#ifdef _WIN32
  localtime_s(&tm, &t);
#else
  localtime_r(&t, &tm);
#endif
  char buf[64];
  if (french) std::snprintf(buf, sizeof buf, "%d %s %d, %02d:%02d", tm.tm_mday, fr[tm.tm_mon % 12], tm.tm_year + 1900, tm.tm_hour, tm.tm_min);
  else std::snprintf(buf, sizeof buf, "%s %d %d, %d:%02d %s", en[tm.tm_mon % 12], tm.tm_mday, tm.tm_year + 1900, tm.tm_hour % 12 == 0 ? 12 : tm.tm_hour % 12, tm.tm_min, tm.tm_hour < 12 ? "AM" : "PM");
  return buf;
}

std::string state_message_text(StateMessage m, int slot, bool french) {
  const std::string n = std::to_string(slot);
  switch (m) {
    case StateMessage::Saved: return french ? "État sauvegardé dans l'emplacement " + n : "State saved to slot " + n;
    case StateMessage::Loaded: return french ? "État chargé depuis l'emplacement " + n : "State loaded from slot " + n;
    case StateMessage::Empty: return french ? "L'emplacement " + n + " est vide" : "Slot " + n + " is empty";
    case StateMessage::OtherGame: return french ? "Cet état vient d'un autre jeu ou d'une autre version : il n'est pas chargé" : "This state is from another game or build: not loaded";
    case StateMessage::OtherVersion: return french ? "Cet état vient d'une version plus ancienne ou plus récente du lecteur : il n'est pas chargé" : "This state was written by another version of the player: not loaded";
    case StateMessage::Corrupt: return french ? "Cet état est endommagé : il n'est pas chargé" : "This state is damaged: not loaded";
    case StateMessage::WriteFailed: return french ? "L'état n'a pas pu être écrit sur le disque" : "The state could not be written to disk";
    case StateMessage::NotNow: return french ? "Impossible pour l'instant, réessayez dans un instant" : "Not possible right now, try again in a moment";
    case StateMessage::Unavailable: return french ? "Les états ne sont pas disponibles (pas de dossier de données)" : "Save states are not available (no data folder)";
  }
  return {};
}

}  // namespace ps2rt

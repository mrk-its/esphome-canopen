#include "canopen_entities.h"
#include "od_writer_frame.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "esphome/core/log.h"
#include "esphome/core/progmem.h"

namespace esphome::canopen_entities {

ESPHOME_LOG_TAG(TAG, "canopen_entities");

using canopen::OD_READ;
using canopen::OD_RPDO;
using canopen::OD_TPDO;
using canopen::OD_WRITE;
using canopen::OdResult;
using RecordSub = canopen::ObjectDictionary::RecordSub;

static constexpr uint16_t remote_slot_index(size_t n) { return 0x4000 + n; }

// metadata subindices, see OBJECT_DICTIONARY.md
static constexpr uint8_t META_NAME = 1;
static constexpr uint8_t META_DEVICE_CLASS = 2;
static constexpr uint8_t META_UNIT = 3;
static constexpr uint8_t META_STATE_CLASS = 4;
static constexpr uint8_t META_MIN_VALUE = 7;
static constexpr uint8_t META_MAX_VALUE = 8;
// numbers: the entity's own limits (traits), for the UI; 7 / 8 are the range of the scaled encoding
static constexpr uint8_t META_NUMBER_MIN = 9;
static constexpr uint8_t META_NUMBER_MAX = 10;
static constexpr uint8_t META_NUMBER_STEP = 11;

uint32_t scale_to_wire(float value, float min_val, float max_val, uint32_t max_int) {
  if (std::isnan(value))
    return max_int;
  float result = std::round((max_int - 1) * (value - min_val) / (max_val - min_val));
  return result < 0 ? 0 : (result > max_int - 1 ? max_int - 1 : (uint32_t) result);
}

float scale_from_wire(uint32_t wire, float min_val, float max_val, uint32_t max_int) {
  if (wire >= max_int)
    return NAN;
  return wire * (max_val - min_val) / (max_int - 1) + min_val;
}

void MappedEntity::init(canopen::CANopenComponent *hub, EntityBase *entity, uint8_t index, uint32_t type) {
  this->hub_ = hub;
  this->entity_ = entity;
  this->index_ = index;
  this->type_ = type;
}

void MappedEntity::add_state(uint8_t size, uint32_t value) {
  if (this->states_count_ == MAX_STATES)
    return;
  this->state_sizes_[this->states_count_] = size;
  this->states_[this->states_count_++] = value;
}

void MappedEntity::set_min_max(float min_value, float max_value) {
  this->has_min_max_ = true;
  this->min_value_ = min_value;
  this->max_value_ = max_value;
  this->meta_highest_ = META_MAX_VALUE;
}

uint32_t MappedEntity::value_to_wire(float value) const {
  switch (this->state_sizes_[0]) {
    case 1:
      return scale_to_wire(value, this->min_value_, this->max_value_, 255);
    case 2:
      return scale_to_wire(value, this->min_value_, this->max_value_, 65535);
    default: {
      uint32_t bits;
      std::memcpy(&bits, &value, sizeof(bits));
      return bits;
    }
  }
}

float MappedEntity::value_from_wire(uint32_t wire) const {
  switch (this->state_sizes_[0]) {
    case 1:
      return scale_from_wire(wire, this->min_value_, this->max_value_, 255);
    case 2:
      return scale_from_wire(wire, this->min_value_, this->max_value_, 65535);
    default: {
      float value;
      std::memcpy(&value, &wire, sizeof(value));
      return value;
    }
  }
}

size_t MappedEntity::meta_string_(uint8_t sub, std::span<char, ENTITY_NAME_BUF_SIZE> buf) const {
  buf[0] = '\0';
  switch (sub) {
    case META_NAME:
      return this->entity_->write_name_to(buf.data(), buf.size());
    case META_DEVICE_CLASS:
      return this->entity_->get_device_class_progmem().write_to(buf.data(), buf.size());
    case META_UNIT: {
      if (!this->has_unit_)
        return 0;
      StringRef unit = this->entity_->get_unit_of_measurement_ref();
      size_t len = std::min(unit.size(), buf.size() - 1);
      std::memcpy(buf.data(), unit.c_str(), len);
      buf[len] = '\0';
      return len;
    }
#ifdef USE_SENSOR
    case META_STATE_CLASS: {
      if (this->state_class_ == sensor::STATE_CLASS_NONE)
        return 0;
      auto state_class = static_cast<sensor::StateClass>(this->state_class_);
      ESPHOME_strncpy_P(buf.data(), LOG_STR_ARG(sensor::state_class_to_string(state_class)), buf.size() - 1);
      buf[buf.size() - 1] = '\0';
      return std::strlen(buf.data());
    }
#endif
    default:
      return 0;
  }
}

OdResult MappedEntity::od_read(canopen::OdStream stream, void *buf, size_t count, size_t *done) {
  uint8_t sub = stream.sub();
  if (stream.index() != this->meta_index() || sub < META_NAME || sub > META_STATE_CLASS)
    return stream.read_original(buf, count, done);
  // a metadata string: copied out of the entity (flash on ESP8266) for every chunk
  char str[ENTITY_NAME_BUF_SIZE];
  size_t len = this->meta_string_(sub, str);
  if (stream.offset() == 0)
    stream.set_size(len);  // size indication for the upload
  size_t total = std::min(stream.size(), len);
  size_t offset = stream.offset();
  size_t n = offset < total ? std::min(count, total - offset) : 0;
  std::memcpy(buf, str + offset, n);
  stream.set_offset(offset + n);
  *done = n;
  return offset + n < total ? OdResult::OD_RESULT_PARTIAL : OdResult::OD_RESULT_OK;
}

OdResult MappedEntity::od_write(canopen::OdStream stream, const void *buf, size_t count, size_t *done) {
  OdResult ret = stream.write_original(buf, count, done);
  uint8_t sub = stream.sub();
  // a whole command (expedited SDO, RPDO or write_od()) runs right away, from the hub's processing
  if (ret == OdResult::OD_RESULT_OK && stream.index() == this->commands_index() && sub >= 1 &&
      sub <= this->states_count_)
    this->command_(sub, this->commands_[sub - 1]);
  return ret;
}

void MappedEntity::command_(uint8_t sub, uint32_t value) {
  switch (this->type_ & 0xFF) {
#ifdef USE_SENSOR
    case ENTITY_TYPE_SENSOR:
    case ENTITY_TYPE_SENSOR_UINT8:
    case ENTITY_TYPE_SENSOR_UINT16:
      static_cast<sensor::Sensor *>(this->entity_)->publish_state(this->value_from_wire(value));
      break;
#endif
#ifdef USE_NUMBER
    case ENTITY_TYPE_NUMBER:
    case ENTITY_TYPE_NUMBER_UINT8:
    case ENTITY_TYPE_NUMBER_UINT16: {
      // through a call, so the number's control() runs (e.g. a modbus_controller number writes its register)
      float number_value = this->value_from_wire(value);
      if (!std::isnan(number_value))
        static_cast<number::Number *>(this->entity_)->make_call().set_value(number_value).perform();
      break;
    }
#endif
#ifdef USE_BINARY_SENSOR
    case ENTITY_TYPE_BINARY_SENSOR:
      static_cast<binary_sensor::BinarySensor *>(this->entity_)->publish_state(value != 0);
      break;
#endif
#ifdef USE_SWITCH
    case ENTITY_TYPE_SWITCH:
      if (value != 0) {
        static_cast<switch_::Switch *>(this->entity_)->turn_on();
      } else {
        static_cast<switch_::Switch *>(this->entity_)->turn_off();
      }
      break;
#endif
#ifdef USE_LIGHT
    case ENTITY_TYPE_LIGHT:
      this->light_command_(sub, value);
      break;
#endif
#ifdef USE_COVER
    case ENTITY_TYPE_COVER:
      this->cover_command_(sub, value);
      break;
#endif
#ifdef USE_ALARM_CONTROL_PANEL
    case ENTITY_TYPE_ALARM:
      this->alarm_command_(value);
      break;
#endif
    default:
      break;
  }
}

size_t MappedEntity::add_to_od(canopen::ObjectDictionary &od) {
  // metadata: strings only if not empty (can2mqtt skips missing subindices), read by od_read()
  std::array<RecordSub, 10> meta;
  size_t n = 0;
  meta[n++] = {0, OD_READ, &this->meta_highest_, 1};
  char str[ENTITY_NAME_BUF_SIZE];
  for (uint8_t sub = META_NAME; sub <= META_STATE_CLASS; sub++) {
    if (this->meta_string_(sub, str) > 0)
      meta[n++] = {sub, OD_READ, nullptr, 0};
  }
  if (this->has_min_max_) {
    meta[n++] = {META_MIN_VALUE, OD_READ, &this->min_value_, 4};
    meta[n++] = {META_MAX_VALUE, OD_READ, &this->max_value_, 4};
  }
#ifdef USE_NUMBER
  switch (this->type_ & 0xFF) {
    case ENTITY_TYPE_NUMBER:
    case ENTITY_TYPE_NUMBER_UINT8:
    case ENTITY_TYPE_NUMBER_UINT16: {
      // copied here, not in add_number(): the traits are set by then
      auto &traits = static_cast<number::Number *>(this->entity_)->traits;
      this->number_limits_ = {traits.get_min_value(), traits.get_max_value(), traits.get_step()};
      meta[n++] = {META_NUMBER_MIN, OD_READ, &this->number_limits_[0], 4};
      meta[n++] = {META_NUMBER_MAX, OD_READ, &this->number_limits_[1], 4};
      meta[n++] = {META_NUMBER_STEP, OD_READ, &this->number_limits_[2], 4};
      this->meta_highest_ = META_NUMBER_STEP;
      break;
    }
    default:
      break;
  }
#endif
  od.add_record(this->meta_index(), meta.data(), n);
  od.set_object(this->meta_index(), this);

  std::array<RecordSub, MAX_STATES + 1> states;
  states[0] = {0, OD_READ, &this->states_count_, 1};
  for (uint8_t i = 0; i < this->states_count_; i++)
    states[i + 1] = {uint8_t(i + 1), OD_READ | OD_TPDO, &this->states_[i], this->state_sizes_[i]};
  od.add_record(this->states_index(), states.data(), this->states_count_ + 1);
  od.set_object(this->states_index(), this);

  // commands: one per state, same size
  std::array<RecordSub, MAX_STATES + 1> commands;
  commands[0] = {0, OD_READ, &this->states_count_, 1};
  for (uint8_t i = 0; i < this->states_count_; i++)
    commands[i + 1] = {uint8_t(i + 1), OD_WRITE | OD_RPDO, &this->commands_[i], this->state_sizes_[i]};
  od.add_record(this->commands_index(), commands.data(), this->states_count_ + 1);
  od.set_object(this->commands_index(), this);
  return n + 2 * (this->states_count_ + 1);
}

void MappedEntity::set_state(uint8_t sub, uint32_t value) {
  if (sub == 0 || sub > this->states_count_ || this->states_[sub - 1] == value)
    return;
  this->states_[sub - 1] = value;
  // before the hub's setup (no OD yet) the value is just stored: the initial TPDO sends it
  this->hub_->request_tpdo(this->states_index(), sub);
}

MappedEntity *CANopenEntities::add_entity_(EntityBase *entity, uint8_t index, uint32_t type) {
  if (this->entities_.size() == this->entities_.capacity()) {
    ESP_LOGE(TAG, "Entity %u: no room", index);
    return nullptr;
  }
  MappedEntity &mapped = this->entities_.emplace_next();
  mapped.init(this->hub_, entity, index, type);
  if (index > this->types_highest_)
    this->types_highest_ = index;
  return &mapped;
}

#ifdef USE_SENSOR
void CANopenEntities::add_sensor(sensor::Sensor *sensor, uint8_t index, uint8_t size, float min_value,
                              float max_value) {
  uint32_t type = size == 1   ? ENTITY_TYPE_SENSOR_UINT8
                  : size == 2 ? ENTITY_TYPE_SENSOR_UINT16
                              : ENTITY_TYPE_SENSOR;
  MappedEntity *entity = this->add_entity_(sensor, index, type);
  if (entity == nullptr)
    return;
  entity->set_sensor_metadata(true, sensor->get_state_class());
  if (size != 4)
    entity->set_min_max(min_value, max_value);
  entity->add_state(size, 0);
  entity->set_state(1, entity->value_to_wire(NAN));
  sensor->add_on_state_callback([entity](float value) { entity->set_value(value); });
}
#endif

#ifdef USE_BINARY_SENSOR
void CANopenEntities::add_binary_sensor(binary_sensor::BinarySensor *sensor, uint8_t index) {
  MappedEntity *entity = this->add_entity_(sensor, index, ENTITY_TYPE_BINARY_SENSOR);
  if (entity == nullptr)
    return;
  entity->add_state(1, 0);
  sensor->add_on_state_callback([entity](bool state) { entity->set_state(1, state ? 1 : 0); });
}
#endif

#ifdef USE_NUMBER
void CANopenEntities::add_number(number::Number *number, uint8_t index, uint8_t size, float min_value,
                              float max_value) {
  uint32_t type = size == 1   ? ENTITY_TYPE_NUMBER_UINT8
                  : size == 2 ? ENTITY_TYPE_NUMBER_UINT16
                              : ENTITY_TYPE_NUMBER;
  MappedEntity *entity = this->add_entity_(number, index, type);
  if (entity == nullptr)
    return;
  if (size != 4)
    entity->set_min_max(min_value, max_value);
  entity->add_state(size, 0);
  entity->set_state(1, entity->value_to_wire(number->state));
  number->add_on_state_callback([entity](float value) { entity->set_value(value); });
}
#endif

#ifdef USE_SWITCH
void CANopenEntities::add_switch(switch_::Switch *sw, uint8_t index) {
  MappedEntity *entity = this->add_entity_(sw, index, ENTITY_TYPE_SWITCH);
  if (entity == nullptr)
    return;
  entity->add_state(1, sw->get_initial_state_with_restore_mode().value_or(false) ? 1 : 0);
  sw->add_on_state_callback([entity](bool state) { entity->set_state(1, state ? 1 : 0); });
}
#endif

#ifdef USE_LIGHT
void CANopenEntities::add_light(light::LightState *light, uint8_t index, uint32_t caps) {
  // version 1: caps in bits 16..23
  MappedEntity *entity = this->add_entity_(light, index, ENTITY_TYPE_LIGHT | (1 << 8) | (caps << 16));
  if (entity == nullptr)
    return;
  // states in layout.py order: state, brightness (brightness or color temperature), color temperature
  entity->add_state(1, 0);
  if (caps & (LIGHT_CAP_BRIGHTNESS | LIGHT_CAP_COLOR_TEMPERATURE))
    entity->add_state(1, 0);
  if (caps & LIGHT_CAP_COLOR_TEMPERATURE) {
    entity->add_state(1, 0);
    auto traits = light->get_traits();
    entity->set_min_max(traits.get_min_mireds(), traits.get_max_mireds());
  }
  entity->update_light();
  // lives as long as the light: allocated once, while the configuration is set up
  light->add_remote_values_listener(new LightListener(entity));  // NOLINT(cppcoreguidelines-owning-memory)
}

void MappedEntity::update_light() {
  const auto &values = static_cast<light::LightState *>(this->entity_)->remote_values;
  uint32_t caps = this->get_caps();
  this->set_state(1, values.get_state() > 0.0f ? 1 : 0);
  if (caps & (LIGHT_CAP_BRIGHTNESS | LIGHT_CAP_COLOR_TEMPERATURE))
    this->set_state(2, percentage_to_wire(values.get_brightness()));
  if (caps & LIGHT_CAP_COLOR_TEMPERATURE)
    this->set_state(3, color_temp_to_wire(values.get_color_temperature()));
}

// sub 1: 0 off, other on; 2: brightness (percentage); 3: color temperature (mireds scaled to 100..1000)
void MappedEntity::light_command_(uint8_t sub, uint32_t value) {
  auto call = static_cast<light::LightState *>(this->entity_)->make_call();
  if (sub == 1) {
    call.set_state(value != 0);
  } else {
    float scaled = sub == 2 ? percentage_from_wire(value) : color_temp_from_wire(value);
    if (std::isnan(scaled))
      return;
    if (sub == 2) {
      call.set_brightness_if_supported(scaled);
    } else {
      call.set_color_temperature_if_supported(scaled);
    }
  }
  call.perform();
}
#endif

#ifdef USE_COVER
// 0 open, 1 opening, 2 closed, 3 closing
static uint32_t cover_state(cover::Cover *cover) {
  switch (cover->current_operation) {
    case cover::COVER_OPERATION_OPENING:
      return 1;
    case cover::COVER_OPERATION_CLOSING:
      return 3;
    default:
      return cover->position == cover::COVER_CLOSED ? 2 : 0;
  }
}

void CANopenEntities::add_cover(cover::Cover *cover, uint8_t index, uint32_t caps) {
  MappedEntity *entity = this->add_entity_(cover, index, ENTITY_TYPE_COVER | (1 << 8) | (caps << 16));
  if (entity == nullptr)
    return;
  // states in layout.py order: state, position, tilt
  entity->add_state(1, 0);
  if (caps & COVER_CAP_POSITION)
    entity->add_state(1, 0);
  if (caps & COVER_CAP_TILT)
    entity->add_state(1, 0);
  entity->update_cover();
  cover->add_on_state_callback([entity]() { entity->update_cover(); });
}

void MappedEntity::update_cover() {
  auto *cover = static_cast<cover::Cover *>(this->entity_);
  uint32_t caps = this->get_caps();
  this->set_state(1, cover_state(cover));
  uint8_t sub = 2;
  if (caps & COVER_CAP_POSITION)
    this->set_state(sub++, percentage_to_wire(cover->position));
  if (caps & COVER_CAP_TILT)
    this->set_state(sub, percentage_to_wire(cover->tilt));
}

// sub 1: 0 stop, 1 open, 2 close; then position, tilt (percentages), the ones in caps
void MappedEntity::cover_command_(uint8_t sub, uint32_t value) {
  auto call = static_cast<cover::Cover *>(this->entity_)->make_call();
  if (sub == 1) {
    if (value == 0) {
      call.set_command_stop();
    } else if (value == 1) {
      call.set_command_open();
    } else if (value == 2) {
      call.set_command_close();
    } else {
      return;
    }
  } else {
    float scaled = percentage_from_wire(value);
    if (std::isnan(scaled))
      return;
    bool position = sub == 2 && (this->get_caps() & COVER_CAP_POSITION);
    if (position) {
      call.set_position(scaled);
    } else {
      call.set_tilt(scaled);
    }
  }
  call.perform();
}
#endif

#ifdef USE_ALARM_CONTROL_PANEL
void CANopenEntities::add_alarm(alarm_control_panel::AlarmControlPanel *alarm, uint8_t index) {
  MappedEntity *entity = this->add_entity_(alarm, index, ENTITY_TYPE_ALARM);
  if (entity == nullptr)
    return;
  entity->add_state(1, alarm->get_state());
  alarm->add_on_state_callback([entity](alarm_control_panel::AlarmControlPanelState state) {
    entity->set_state(1, static_cast<uint32_t>(state));
  });
}

void MappedEntity::alarm_command_(uint32_t value) {
  auto *alarm = static_cast<alarm_control_panel::AlarmControlPanel *>(this->entity_);
  switch (value) {
    case 0:
      alarm->disarm();
      break;
    case 1:
      alarm->arm_away();
      break;
    case 2:
      alarm->arm_home();
      break;
    case 3:
      alarm->arm_night();
      break;
    case 4:
      alarm->arm_vacation();
      break;
    case 5:
      alarm->arm_custom_bypass();
      break;
    case 127:
      // through a call, like the arm/disarm commands, so the platform's control() runs
      alarm->make_call().triggered().perform();
      break;
    default:
      break;
  }
}
#endif

bool CANopenEntities::send_od_write(uint8_t node_id, uint16_t index, uint8_t sub, uint32_t value, uint8_t size,
                                    bool old_format) {
  if (size == 0 || size > 4 || node_id == 0 || node_id > 127)
    return false;
  uint8_t data[8];
  if (node_id == this->node_id_) {
    encode_old_od_writer_frame(data, node_id, index, sub, value);
    return this->hub_->write_od(index, sub, data + 4, size) == OdResult::OD_RESULT_OK;
  }
  if (this->od_writer_mpdo_ && !old_format) {
    // a PDO of ours (TPDO 7's COB-ID), so only in OPERATIONAL (CiA 301), which is also what the target requires
    if (this->hub_->get_nmt_state() != canopen::NMTState::NMT_STATE_OPERATIONAL) {
      ESP_LOGW(TAG, "OD writer: not OPERATIONAL, write to node 0x%02x 0x%04x:%u dropped", node_id, index, sub);
      return false;
    }
    encode_dam_mpdo_frame(data, node_id, index, sub, value, size);
    return this->hub_->send_frame(OD_WRITER_COB_ID + this->node_id_, data, 8);
  }
  encode_old_od_writer_frame(data, node_id, index, sub, value);
  return this->hub_->send_frame(OD_WRITER_COB_ID + node_id, data, 4 + size);
}

void CANopenEntities::handle_od_writer_frame(const uint8_t *data, uint8_t len) {
  OdWriterFrame frame;
  if (!decode_od_writer_frame(data, len, this->node_id_, frame))
    return;
  size_t value_len = frame.len;
  if (frame.dam) {
    // PDOs exist only in OPERATIONAL (CiA 301); the old format has always been accepted in any state
    if (this->hub_->get_nmt_state() != canopen::NMTState::NMT_STATE_OPERATIONAL)
      return;
    // the value is padded to 4 bytes; an object of another size is left for write_od() to reject
    size_t size = this->hub_->get_od().value_size(frame.index, frame.sub);
    if (size >= 1 && size < value_len)
      value_len = size;
  }
  OdResult ret = this->hub_->write_od(frame.index, frame.sub, frame.value, value_len);
  if (ret != OdResult::OD_RESULT_OK) {
    ESP_LOGW(TAG, "OD writer: 0x%04x:%u (%u bytes) not written: %d", frame.index, frame.sub,
             static_cast<unsigned>(value_len), static_cast<int>(ret));
  } else {
    ESP_LOGD(TAG, "OD writer: 0x%04x:%u written", frame.index, frame.sub);
    // Answer even if nothing changed: a sender with a stale copy of the state (it rebooted, or missed the TPDO) sent
    // the wrong command, and without a change it would never learn. Not for RPDOs: linked nodes could loop.
    uint16_t state_index;
    if (od_writer_state_index(frame.index, state_index))
      this->hub_->request_tpdo(state_index, frame.sub);
  }
}

uint32_t encode_remote_cmd(uint8_t encoding, float value, uint8_t size, float min_value, float max_value) {
  switch (encoding) {
    case REMOTE_CMD_PERCENTAGE:
      return percentage_to_wire(value);
    case REMOTE_CMD_COLOR_TEMP:
      return color_temp_to_wire(value);
    case REMOTE_CMD_SCALED:
      return scale_to_wire(value, min_value, max_value, size == 1 ? 255 : 65535);
    case REMOTE_CMD_REAL32: {
      uint32_t raw;
      std::memcpy(&raw, &value, sizeof(raw));
      return raw;
    }
    default:
      return static_cast<uint32_t>(value);
  }
}

void CANopenEntities::setup() {
  if (this->od_writer_)
    this->hub_->add_frame_listener(this->od_writer_listener_);
  auto &od = this->hub_->get_od();
  // what is added below, for check_od_usage_(): records, record subs, handlers
  auto &[records, subs, handlers] = this->od_used_;
#ifdef CANOPEN_ENTITIES_REMOTE_SLOTS
  for (size_t n = 0; n < this->slots_.size(); n++) {
    RemoteSlot &slot = this->slots_[n];
    uint16_t index = remote_slot_index(n);
    od.add_record(index, {{0, OD_READ, &slot.highest, 1}, {1, OD_READ | OD_RPDO, &slot.value, slot.size}});
    od.set_object(index, &slot);
    records++, subs += 2, handlers++;
  }
#endif
  // 0x2001: one allocation, freed when the OD has copied it
  std::vector<RecordSub> types;
  types.reserve(this->entities_.size() + 1);
  types.push_back({0, OD_READ, &this->types_highest_, 1});
  for (auto &entity : this->entities_) {
    types.push_back({entity.get_index(), OD_READ, entity.type_storage(), 4});
    subs += entity.add_to_od(od);
    records += 3, handlers += 3;
  }
  od.add_record(0x2001, types.data(), types.size());
  od.add_record(0x3002, {{0, OD_READ, &this->layout_highest_, 1}, {1, OD_READ, &this->layout_hash_, 4}});
  this->tpdo_request_object_.hub = this->hub_;
  od.add_record(0x3001, {{0, OD_READ, &this->tpdo_request_object_.highest, 1},
                         {1, OD_WRITE, &this->tpdo_request_object_.mask, 1}});
  od.set_object(0x3001, &this->tpdo_request_object_);
  records += 3, subs += types.size() + 2 + 2, handlers++;
  this->check_od_usage_();
#ifdef CANOPEN_ENTITIES_TPDO_REQUESTS
  this->hub_->add_on_nmt_state_callback([this](canopen::NMTState state) {
    if (state != canopen::NMTState::NMT_STATE_OPERATIONAL)
      return;
    for (auto &request : this->tpdo_requests_)
      request.pending = true;
    this->schedule_tpdo_requests_();
  });
  this->hub_->add_on_heartbeat_callback([this](uint8_t node_id, canopen::NMTState state) {
    // becoming OPERATIONAL asks everyone anyway
    if (state != canopen::NMTState::NMT_STATE_BOOTUP ||
        this->hub_->get_nmt_state() != canopen::NMTState::NMT_STATE_OPERATIONAL)
      return;
    if (mark_tpdo_request(this->tpdo_requests_.data(), this->tpdo_requests_.size(), node_id))
      this->schedule_tpdo_requests_();
  });
#endif
}

#ifdef CANOPEN_ENTITIES_TPDO_REQUESTS
// One timer for all: requests marked while it runs go out with it, at most one per remote node.
void CANopenEntities::schedule_tpdo_requests_() {
  if (this->tpdo_requests_scheduled_)
    return;
  this->tpdo_requests_scheduled_ = true;
  this->set_timeout(TPDO_REQUEST_TIMEOUT_ID, tpdo_request_delay_ms(this->node_id_), [this]() {
    this->tpdo_requests_scheduled_ = false;
    this->send_tpdo_requests_();
  });
}

void CANopenEntities::send_tpdo_requests_() {
  // left pending: becoming OPERATIONAL again asks everyone
  if (this->hub_->get_nmt_state() != canopen::NMTState::NMT_STATE_OPERATIONAL)
    return;
  bool retry = false;
  for (auto &request : this->tpdo_requests_) {
    if (!request.pending)
      continue;
    // the bus may be busy now
    if (this->send_od_write(request.node_id, 0x3001, 1, request.mask, 1, false)) {
      request.pending = false;
    } else {
      retry = true;
    }
  }
  if (retry)
    this->schedule_tpdo_requests_();
}
#endif

// layout.od_counts() must match what setup() adds: records and handlers exactly, record subs as an upper bound
// (metadata strings that are empty at runtime aren't added). A shortfall only wastes table space; an excess fails
// the hub's finalize() anyway, but this names the component.
void CANopenEntities::check_od_usage_() {
  auto &used = this->od_used_;
  auto &declared = this->od_declared_;
  if (used[0] != declared[0] || used[1] > declared[1] || used[2] != declared[2]) {
    ESP_LOGE(TAG, "OD usage doesn't match layout.od_counts(): records %u/%u, subs %u/%u, handlers %u/%u", used[0],
             declared[0], used[1], declared[1], used[2], declared[2]);
  }
}

void CANopenEntities::dump_config() {
  ESP_LOGCONFIG(TAG, "CANopen entities:");
  ESP_LOGCONFIG(TAG, "  TPDO layout hash: %08" PRIx32, this->layout_hash_);
  ESP_LOGCONFIG(TAG, "  OD used/declared: records %u/%u, subs %u/%u, handlers %u/%u", this->od_used_[0],
                this->od_declared_[0], this->od_used_[1], this->od_declared_[1], this->od_used_[2],
                this->od_declared_[2]);
  ESP_LOGCONFIG(TAG, "  OD writer: %s", YESNO(this->od_writer_));
  ESP_LOGCONFIG(TAG, "  OD writer sends DAM-MPDO: %s", YESNO(this->od_writer_mpdo_));
#ifdef CANOPEN_ENTITIES_TPDO_REQUESTS
  for (const auto &request : this->tpdo_requests_)
    ESP_LOGCONFIG(TAG, "  TPDO request: node 0x%02x, mask 0x%02x", request.node_id, request.mask);
#endif
#ifdef CANOPEN_ENTITIES_REMOTE_SLOTS
  for (size_t n = 0; n < this->slots_.size(); n++)
    ESP_LOGCONFIG(TAG, "  Remote state slot %u (0x%04x): %u B", (unsigned) n, remote_slot_index(n), this->slots_[n].size);
#endif
  for (auto &entity : this->entities_) {
    ESP_LOGCONFIG(TAG, "  Entity %u: type %" PRIu32, entity.get_index(), entity.get_type());
  }
}

}  // namespace esphome::canopen_entities

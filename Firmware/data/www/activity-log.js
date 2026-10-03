/* Measurement grouping is metadata-driven: message wording never sets boundaries. */
(function(root, factory) {
  var api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.KHActivityLog = api;
})(typeof window !== 'undefined' ? window : this, function() {
  'use strict';
  function createModel(limit) {
    var entries = [];
    function append(entry) {
      if (!entry || typeof entry.text !== 'string' || !entry.text) return;
      entries.push({t: entry.t === 'error' ? 'error' : 'msg', text: entry.text,
        ts: Number(entry.ts) || 0, measurement: Number(entry.measurement) || 0});
      if (entries.length > limit) entries.splice(0, entries.length - limit);
    }
    return {
      append: append,
      replace: function(items) { entries = []; (items || []).forEach(append); },
      groups: function() {
        var groups = [], byRun = Object.create(null), general = null;
        entries.forEach(function(entry) {
          var group;
          if (entry.measurement) {
            general = null;
            group = byRun[entry.measurement];
            if (!group) {
              group = {key:'run-' + entry.measurement, measurement:entry.measurement, entries:[]};
              byRun[entry.measurement] = group;
              groups.push(group);
            }
          } else {
            if (!general) {
              general = {key:'general-' + entry.ts + '-' + groups.length, measurement:0, entries:[]};
              groups.push(general);
            }
            group = general;
          }
          group.entries.push(entry);
        });
        return groups.reverse().map(function(g) {
          return {key:g.key, measurement:g.measurement, entries:g.entries.slice().reverse()};
        });
      }
    };
  }
  function mount(container, limit) {
    var model = createModel(limit || 40);
    function time(ts) {
      if (ts < 946684800) return 'Time unavailable';
      return new Date(ts * 1000).toLocaleString(undefined, {month:'short',day:'numeric',
        hour:'2-digit',minute:'2-digit',second:'2-digit'});
    }
    function element(tag, cls, value) {
      var el = document.createElement(tag);
      el.className = cls;
      if (value !== undefined) el.textContent = value;
      return el;
    }
    function render() {
      var open = Object.create(null);
      container.querySelectorAll('details[data-group]').forEach(function(el) { open[el.dataset.group] = el.open; });
      var scroll = container.scrollTop;
      container.textContent = '';
      var groups = model.groups();
      if (!groups.length) container.appendChild(element('p','activity-empty','No recent activity.'));
      groups.forEach(function(group) {
        var details = element('details','activity-group');
        details.dataset.group = group.key;
        details.open = open[group.key] !== false;
        var first = group.entries[group.entries.length - 1];
        var summary = element('summary','activity-summary');
        summary.appendChild(element('span','activity-title',group.measurement ? 'KH measurement' : 'System / other activity'));
        summary.appendChild(element('span','activity-meta',time(first.ts) + ' · ' + group.entries.length + ' retained entries'));
        details.appendChild(summary);
        group.entries.forEach(function(entry) {
          var row = element('div','log-entry ' + entry.t);
          row.appendChild(element('span','log-time',time(entry.ts)));
          // Never use innerHTML: log content can include broker/device-provided text.
          row.appendChild(element('span','log-text',entry.text));
          details.appendChild(row);
        });
        container.appendChild(details);
      });
      if (scroll > 0) container.scrollTop = scroll;
    }
    render();
    return {
      append: function(entry) { model.append(entry); render(); },
      replace: function(entries) { model.replace(entries); render(); }
    };
  }
  return {createModel:createModel, mount:mount};
});
